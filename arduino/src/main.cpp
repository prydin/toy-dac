#include <Arduino.h>
#include <LiquidCrystal_I2C.h>
#include <OneButton.h>
#include "AcceleratedRotaryEncoder.h"
#include "I2C_eeprom.h"

I2C_eeprom eeprom(0x50, I2C_DEVICESIZE_24LC16);

constexpr uint8_t kLcdAddress = 0x27;
constexpr uint8_t kLcdColumns = 20;
constexpr uint8_t kLcdRows = 4;
constexpr uint8_t kDACdAddress = 0x60;
constexpr time_t kBounceGuardDuration = 200; // in milliseconds

// IO pins
constexpr uint8_t kVolumeKnobPinA = 3;
constexpr uint8_t kVolumeKnobPinB = 4;
constexpr uint8_t kAttnButtonPin = 1;

constexpr uint8_t kMinVolume = 0;
constexpr uint8_t kMaxVolume = 255;
constexpr uint8_t kDefaultVolume = 128;

// DAC Control bits and registers
constexpr uint8_t kDACRateRegister = 0;
constexpr uint8_t kDACFifoRegister = 1;
constexpr uint8_t kDACStatusRegister = 2;
constexpr uint8_t kDACControlRegister = 3;
constexpr uint8_t kDACASRCErrorRegister0 = 4;
constexpr uint8_t kDACASRCErrorRegister1 = 5;
constexpr uint8_t kDACAdjustmentRegister0 = 6;
constexpr uint8_t kDACAdjustmentRegister1 = 7;
constexpr uint8_t kDACAdjustmentRegister2 = 8;
constexpr uint8_t kDACAdjustmentRegister3 = 9;
constexpr uint8_t kDACVolumetRegister = 12;
constexpr uint8_t kDACInputBitsRegister = 17;
// ISI compensation, signed 16-bit little-endian per channel. Write the low
// byte first; the high-byte write makes the value take effect.
constexpr uint8_t kDACIsiLeftRegister = 18;   // 0x12 (lo), 0x13 (hi)
constexpr uint8_t kDACIsiRightRegister = 20;  // 0x14 (lo), 0x15 (hi)
// TEST (diagnostic): bit 0 silences the left modulator input, bit 1 the right.
constexpr uint8_t kDACTestRegister = 22;      // 0x16


// Control bits for the DAC
constexpr uint8_t kDACControlDither = 0; 
constexpr uint8_t kDACControlTestTone = 1;
constexpr uint8_t kDACControlInhibitInterpolation = 2;
constexpr uint8_t kDACControlOutputMute = 3;
constexpr uint8_t kDACControlInputMute = 4;
constexpr uint8_t kDACControlAttenuation = 5;
constexpr uint8_t kDACControlAttenuationMask = 0x03 << kDACControlAttenuation;
// Bit 7 set = return-to-zero output coding on (default 0 = normal NRZ output).
constexpr uint8_t kDACControlRZ = 7;

// Timeout before settings changes are applied to EEPROM
constexpr time_t kSettingsChangeTimeout = 1000; // in milliseconds

// EEPROM addresses for storing settings
constexpr uint16_t kEEPROMUserSettingAddress = 0x00;
constexpr uint16_t kEEPROMDitherAddress = 0x02;

AcceleratedRotaryEncoder volumeKnob(kVolumeKnobPinA, kVolumeKnobPinB); // Pins 1 and 4 for the rotary encoder

struct alignas(4) UserSettings
{
    float volume;
    uint8_t attenuation;
    bool ditherEnabled;
    bool inhibitInterpolation;
};

struct DACStatus
{
    float fs;
    uint8_t fifoFullness;
    bool rateLocked;
    bool ditherEnabled;
    bool testToneEnabled;
    bool inhibitInterpolation;
    bool inputMute;
    bool outputMute;
    float volume;
    int32_t asrcAdjustment;
    int16_t asrcError;
    uint8_t inputBits;
    uint8_t attenuation;
    bool inputBitsValid;
};

LiquidCrystal_I2C lcd(kLcdAddress, kLcdColumns, kLcdRows);

UserSettings userSettings;

OneButton attnButton(kAttnButtonPin , true); // Pin 1, active low
bool settingsDirty = true;

// Increments locally with no I2C involved, isolates Arduino-side bugs from bus/DAC issues.
uint16_t debugCounter = 0;

// Print attenuation setting on the LCD based on the control bits in the DAC
void printAttenuation(const uint8_t att)
{
    lcd.setCursor(12, 1);
    lcd.print("Att: " + String(att) + "dB");
}

void printVolume(const float volume)
{
    lcd.setCursor(7, 3);
    lcd.print(String(-volume, 0) + "dB  ");
}

// Quick update of user control settings to be used when quickly reflecting changes on the LCD
// without having to query the DAC over I2C.
void printUserSettings(const UserSettings &settings)
{
    printAttenuation(settings.attenuation);
    printVolume(settings.volume);
}

// Used for the actual status of the DAC. To be called once per second
void printDACStatus(const DACStatus &status)
{
    printUserSettings(userSettings);
    lcd.setCursor(0, 0); 
    lcd.print((status.rateLocked ? String(status.fs, 1) : "--.-") + "kHz");
    lcd.setCursor(14, 0); 
    String inputBits = "-- bit";
    if (status.inputBitsValid && status.inputBits > 0 && status.inputBits <= 32)
        inputBits = String(status.inputBits) + " bit";
    lcd.print(inputBits);
    lcd.setCursor(0, 1);
    lcd.print("FIFO: " + String(status.fifoFullness) + "% ");
    lcd.setCursor(0, 2);
}

bool readDACRegister(uint8_t reg, uint8_t &value)
{
    Wire.beginTransmission(kDACdAddress);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0)
    {
        Serial.printf("Failed to select DAC reg %02X\n", reg);
        return false;
    }
    if (Wire.requestFrom(kDACdAddress, (uint8_t)1) != 1)
    {
        Serial.printf("Failed to request DAC reg %02X\n", reg);
        return false;
    }
    if (Wire.available() == 1)
    {
        value = Wire.read();
        // Serial.printf("Read byte from reg %02X: %02X\n", reg, value);
        return true;
    }
    Serial.printf("Failed to read byte from reg %02X\n", reg);
    return false;
}

bool writeDACRegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(kDACdAddress);
    Wire.write(reg);
    Wire.write(value);
    if (Wire.endTransmission() != 0)
    {
        Serial.printf("Failed to write byte to reg %02X\n", reg);
        return false;
    }
    Serial.printf("Wrote byte to reg %02X: %02X\n", reg, value);
    return true;
}

void readDACStatus(DACStatus &status)
{
    uint8_t fsByte, fifoByte, controlByte, adjustment0, adjustment1, adjustment2, adjustment3, asrcError0, asrcError1, volumeByte;
    if(readDACRegister(kDACVolumetRegister, volumeByte)) {
        status.volume = -((float)volumeByte)/2;
    }
    if (readDACRegister(0, fsByte))
    {
        status.fs = fsByte & 0x80 ? 48.0 * float(fsByte & 0x7) : 44.1 * float(fsByte & 0x7);
        status.rateLocked = fsByte != 0;
    }
    if(readDACRegister(1, fifoByte)) {
        status.fifoFullness = fifoByte / 255.0 * 100;
    }
    
    status.inputBitsValid = readDACRegister(kDACInputBitsRegister, status.inputBits);
    
    if(readDACRegister(kDACControlRegister, controlByte)) { 
        status.ditherEnabled = (controlByte & (1 << kDACControlDither)) != 0;
    }
    if(readDACRegister(kDACControlRegister, controlByte)) {
        status.testToneEnabled = (controlByte & (1 << kDACControlTestTone)) != 0;
        status.inhibitInterpolation = (controlByte & (1 << kDACControlInhibitInterpolation)) != 0;
        status.inputMute = (controlByte & (1 << kDACControlInputMute)) != 0;
        status.outputMute = (controlByte & (1 << kDACControlOutputMute)) != 0;
    }
    if(readDACRegister(kDACAdjustmentRegister0, adjustment0) &&
       readDACRegister(kDACAdjustmentRegister1, adjustment1) &&
       readDACRegister(kDACAdjustmentRegister2, adjustment2) &&
       readDACRegister(kDACAdjustmentRegister3, adjustment3))
    {
        status.asrcAdjustment = (uint32_t(adjustment0) ) |
                                (uint32_t(adjustment1) << 8) |
                                (uint32_t(adjustment2) << 16) |
                                (uint32_t(adjustment3) << 24);
    }
    if(readDACRegister(kDACASRCErrorRegister0, asrcError0) &&
       readDACRegister(kDACASRCErrorRegister1, asrcError1))
    {
        status.asrcError = (uint16_t(asrcError0) ) |
                           (uint16_t(asrcError1) << 8);
    }
    if(readDACRegister(kDACControlRegister, controlByte)) {
        status.attenuation = (controlByte & kDACControlAttenuationMask) >> kDACControlAttenuation;
    }
}

void updateDACControl(uint8_t controlValue, uint8_t updateMask)
{
    uint8_t currentValue;
    if (readDACRegister(kDACControlRegister, currentValue))
    {
        uint8_t newValue = (currentValue & ~updateMask) | (controlValue & updateMask);
        writeDACRegister(kDACControlRegister, newValue);
    }
}

void setVolume(uint8_t volume)
{
    writeDACRegister(kDACVolumetRegister, volume);
    printVolume(volume);
}

void setDither(bool enable)
{
    updateDACControl(enable ? (1 << kDACControlDither) : 0, 1 << kDACControlDither);
}

void setAttenuation(uint8_t attenuation)
{
    attenuation &= 0x03;
    updateDACControl(attenuation << kDACControlAttenuation, kDACControlAttenuationMask);
    printAttenuation(attenuation);
}

void setTestTone(bool enable)
{
    updateDACControl(enable ? (1 << kDACControlTestTone) : 0, 1 << kDACControlTestTone);
    // printTestTone(enable);
}

void setInhibitInterpolation(bool enable)
{
    updateDACControl(enable ? (1 << kDACControlInhibitInterpolation) : 0, 1 << kDACControlInhibitInterpolation);

}

void setInputMute(bool enable)
{
    updateDACControl(enable ? (1 << kDACControlInputMute) : 0, 1 << kDACControlInputMute);
    // printInputMute(enable);
}

void setOutputMute(bool enable)
{
    updateDACControl(enable ? (1 << kDACControlOutputMute) : 0, 1 << kDACControlOutputMute);
    // printOutputMute(enable);
}

bool readIsi(uint8_t reg, int16_t &value)
{
    uint8_t lo, hi;
    if (!readDACRegister(reg, lo) || !readDACRegister(reg + 1, hi)) {
        return false;
    }
    value = static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    return true;
}

bool writeIsi(uint8_t reg, int16_t value)
{
    const uint16_t raw = static_cast<uint16_t>(value);
    // Low byte first: it is staged until the high byte commits both.
    return writeDACRegister(reg, raw & 0xFF) && writeDACRegister(reg + 1, raw >> 8);
}

void printIsi()
{
    int16_t left, right;
    if (readIsi(kDACIsiLeftRegister, left) && readIsi(kDACIsiRightRegister, right)) {
        Serial.printf("ISI comp: L=%d R=%d\n", left, right);
    } else {
        Serial.println("ISI comp: could not read DAC registers.");
    }
}

// Handles the ISI compensation commands. Returns false for other commands.
bool processIsiCommand(int command)
{
    static int16_t step = 8;
    uint8_t reg;
    int16_t delta;
    switch (command) {
    case '[': reg = kDACIsiLeftRegister;  delta = -step; break;
    case ']': reg = kDACIsiLeftRegister;  delta = step;  break;
    case '{': reg = kDACIsiRightRegister; delta = -step; break;
    case '}': reg = kDACIsiRightRegister; delta = step;  break;
    case 'k':
        step = (step >= 512) ? 1 : step * 8;
        Serial.printf("ISI step: %d\n", step);
        return true;
    case 'z':
        if (!writeIsi(kDACIsiLeftRegister, 0) || !writeIsi(kDACIsiRightRegister, 0)) {
            Serial.println("ISI comp: write failed.");
        }
        printIsi();
        return true;
    case 'c':
        printIsi();
        return true;
    case 's': {
        // Cycle channel silence: none -> left silent -> right silent -> none.
        uint8_t test;
        if (!readDACRegister(kDACTestRegister, test)) {
            Serial.println("Silence: could not read TEST register.");
            return true;
        }
        const uint8_t current = test & 0x03;
        const uint8_t next = (current == 0x00) ? 0x01 : (current == 0x01) ? 0x02 : 0x00;
        if (!writeDACRegister(kDACTestRegister, (test & ~0x03) | next)) {
            Serial.println("Silence: write failed.");
            return true;
        }
        Serial.println(next == 0x01 ? "Silence: left silent" :
                       next == 0x02 ? "Silence: right silent" : "Silence: off (both playing)");
        return true;
    }
    default:
        return false;
    }
    int16_t value;
    if (!readIsi(reg, value)) {
        Serial.println("ISI comp: read failed.");
        return true;
    }
    const int32_t next = constrain(static_cast<int32_t>(value) + delta, -32768, 32767);
    if (!writeIsi(reg, static_cast<int16_t>(next))) {
        Serial.println("ISI comp: write failed.");
        return true;
    }
    printIsi();
    return true;
}

void processSerialCommand()
{
    if (Serial.available() == 0) {
        return;
    }

    const int command = Serial.read();
    if (command == '\r' || command == '\n' || command == ' ' || command == '\t') {
        return;
    }
    if (processIsiCommand(command)) {
        return;
    }
    if (command != 'r' && command != 'a' && command != 'd' && command != 'i') {
        Serial.println("Unknown command. Use r: toggle RZ, a: cycle attenuation, d: toggle dither, i: toggle ASRC bypass,");
        Serial.println("[ ] { } k z c: ISI compensation (left -/+, right -/+, step, zero, show), s: cycle channel silence.");
        return;
    }

    uint8_t controlValue;
    if (!readDACRegister(kDACControlRegister, controlValue)) {
        Serial.println("Serial command failed: could not read DAC control register.");
        return;
    }

    switch (command) {
    case 'r':
        controlValue ^= 1 << kDACControlRZ;
        break;
    case 'a': {
        const uint8_t attenuation = ((controlValue >> kDACControlAttenuation) + 1) & 0x03;
        controlValue = (controlValue & ~kDACControlAttenuationMask) |
                       (attenuation << kDACControlAttenuation);
        break;
    }
    case 'd':
        controlValue ^= 1 << kDACControlDither;
        break;
    case 'i':
        controlValue ^= 1 << kDACControlInhibitInterpolation;
        break;
    }

    if (!writeDACRegister(kDACControlRegister, controlValue)) {
        Serial.println("Serial command failed: could not write DAC control register.");
        return;
    }

    switch (command) {
    case 'r':
        // Bit set means RZ coding is on; clear means normal NRZ output.
        Serial.println((controlValue & (1 << kDACControlRZ)) ? "RZ: on" : "RZ: off");
        break;
    case 'a': {
        const uint8_t attenuation = (controlValue & kDACControlAttenuationMask) >>
                                    kDACControlAttenuation;
        if (attenuation == 3)
            Serial.println("Attenuation: 3.2 dB");
        else
            Serial.printf("Attenuation: %u dB\n", static_cast<unsigned int>(attenuation));
        break;
    }
    case 'd':
        userSettings.ditherEnabled = (controlValue & (1 << kDACControlDither)) != 0;
        settingsDirty = true;
        Serial.println(userSettings.ditherEnabled ? "Dither: on" : "Dither: off");
        break;
    case 'i':
        userSettings.inhibitInterpolation = (controlValue & (1 << kDACControlInhibitInterpolation)) != 0;
        settingsDirty = true;
        Serial.println(userSettings.inhibitInterpolation ? "ASRC bypass: on" : "ASRC bypass: off");
        break;
    }
}

void setup()
{
    Serial.begin(9600);

    // Try to communicate the DAC by reading the control register
    delay(100);
    Wire.begin();
    uint8_t controlValue;
    bool dacGood = false;
    for(int i = 0; i < 5; i++) {
        if(readDACRegister(kDACControlRegister, controlValue)) {
            dacGood = true;
            setOutputMute(true);
            break;
        }
        Serial.println("DAC not responding, retrying...");
        delay(1000);
    }
    
    // Wait until everything has settled
    delay(1000);
    lcd.init();
    lcd.backlight();
    lcd.setCursor(0, 0);
    lcd.clear();

    // Initial wait for DAC failed, but now we have a display so we can tell
    // the user about it.
    if(!dacGood) {
        String message = "DAC not responding";
        lcd.setCursor(10 - message.length() / 2, 0);
        lcd.print(message);
        int count = 0;
        String blank = "          ";
        while(!readDACRegister(kDACControlRegister, controlValue)) {
            Serial.println("Waiting for DAC to respond (second pass)...");
            delay(1000);
            count++;
            lcd.setCursor(10 - blank.length() / 2, 1);
            lcd.print(blank); // Clear previous dots
            lcd.setCursor(10 - blank.length() / 2 + count % blank.length(), 1);
            lcd.print("*");
        }
        lcd.clear();
    }
    dacGood = true;
    setOutputMute(true);

    int result = eeprom.begin();
    Serial.println("EEPROM begin result: " + String(result));
    result = eeprom.readBlock(kEEPROMUserSettingAddress, (uint8_t*) &userSettings, sizeof(userSettings));
    Serial.println("EEPROM read result: " + String(result));

    if(result != sizeof(userSettings)) {
        // Set default values if not successfully read from EEPROM
        userSettings.ditherEnabled = false; // Default value for dither
        userSettings.volume = kDefaultVolume;
    } else if (!(userSettings.volume >= kMinVolume && userSettings.volume <= kMaxVolume)) {
          Serial.println("Invalid EEPROM volume; using default");
        userSettings.volume = kDefaultVolume;
    }
    // Rotary encoder pins
    pinMode(kVolumeKnobPinA, INPUT);
    pinMode(kVolumeKnobPinB, INPUT); 
    pinMode(kAttnButtonPin, INPUT_PULLUP); 

    attnButton.attachClick([]() {
        userSettings.attenuation = (userSettings.attenuation + 1) % 4; // Cycle through 0, 1, 2, 3
        setAttenuation(userSettings.attenuation);
        settingsDirty = true;
    });

    const auto restoredVolume = static_cast<uint8_t>(userSettings.volume);
    userSettings.volume = restoredVolume;
    volumeKnob.setMaxPosition(kMaxVolume);
    volumeKnob.setMinPosition(kMinVolume);
    volumeKnob.setPosition(restoredVolume);

    setDither(true); // We lack a button for this, so always enable dither
    setVolume(restoredVolume);
    setOutputMute(false);
    userSettings.inhibitInterpolation = false;
    setInhibitInterpolation(userSettings.inhibitInterpolation);
    Serial.println("Serial commands: r: toggle RZ, a: cycle attenuation (0, 1, 2, 3.2 dB), d: toggle dither, i: toggle ASRC bypass.");
    Serial.println("ISI compensation: [ ] left -/+, { } right -/+, k: cycle step (1/8/64/512), z: zero both, c: show. s: cycle channel silence.");
}

void loop()
{
    static DACStatus status = {0.0, 0, false, false, false, false, false};
    static time_t lastUpdate = 0;
    static time_t lastChange = millis();
    static bool userSettingsUpdatePending = false;
    long volume;

    /*
    Serial.print(digitalRead(kVolumeKnobPinA));
    Serial.print(" ");
    Serial.print(digitalRead(kVolumeKnobPinB));
    Serial.println();
    */

    // Tick the controls
    attnButton.tick();
    volumeKnob.tick();
    processSerialCommand();

    if (volumeKnob.getNewPosition(volume)) {
        settingsDirty = true;
        userSettings.volume = volume;
        setVolume(volume);
        printVolume(volume);
    }

    if(settingsDirty) {
        userSettingsUpdatePending = true;
        lastChange = millis();
    }

    if (userSettingsUpdatePending && (millis() - lastChange >= kSettingsChangeTimeout)) {
        int result = eeprom.writeBlock(kEEPROMUserSettingAddress, (uint8_t*)  &userSettings, sizeof(userSettings));
        Serial.println("EEPROM write result: " + String(result));
        userSettingsUpdatePending = false;
    }

    // Full update of DAC status
    if (millis() - lastUpdate >= 1000)
    {
        readDACStatus(status);
        printDACStatus(status);

        uint8_t low, high;
        readDACRegister(10, low);
        readDACRegister(11, high);

        settingsDirty = false;
        lastUpdate = millis();
        //Serial.printf("ASRC Error: %d, ASRC Adjustment: %d, FIFO: %u, Servo FIFO: %u\n", status.asrcError, status.asrcAdjustment, status.fifoFullness, servoFifo);
        //Serial.printf("FIFO servo bytes: %02X %02X\n", low, high);
    }
}