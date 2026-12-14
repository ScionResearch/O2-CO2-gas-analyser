#include "defines.h"
#include "FlashStorage_SAMD.h"

uint32_t slowLoopTimeStamp = 0;
uint32_t mediumLoopTimeStamp = 0;
uint32_t adcSampleTimeStamp = 0;

// Forward declarations
void setLED(uint32_t colour);
void updateLED();
uint16_t serialConfigFromParts(uint8_t parity, uint8_t stopBits, uint8_t dataBits);
void serialConfigToParts(uint16_t config, uint16_t &stopBits, uint16_t &parity, uint16_t &dataBits);
void configToHolding();
bool holdingToConfig();
void sensorsToInputs();
float vapourPressure(float temperatureC, float relativeHumidity);
float absoluteHumidity(float temperatureC, float vapourPressure);
void setErrorState(uint8_t statusItem_bp, uint8_t errorCode_bm);
uint8_t getErrorState(uint8_t statusItem_bp);
bool startSHTmeasurement();
bool finishSHTmeasurement();
void applySHTResult(bool hasError);
bool updateAmbientTemp();
bool updateHeaterTemp();
bool updateO2();
bool updateCO2(uint32_t lastReading_ts);
void updateCalibrationTelemetry(bool configSavePending);

calibration_status::Status calibrationStatus;
float lastCommittedHeaterSetpointC = 0.0f;


void setup() {
  asm(".global _printf_float");

  Serial.begin(115200);

  systemState.state = STATE_STARTUP;
  // LED init
  led.begin();
  led.clear();
  updateLED();

  uint32_t startTime = millis();
  while (!Serial) {
    delay(100);
    updateLED();
    if (millis() - startTime >= 5000) {
      break;
    }
  }

  // Started after the serial wait, which does not feed the watchdog
  wdt_init(WDT_CONFIG_PER_2K);

  // EEPROM init
  uint8_t eepromVersion = EEPROM.read(0);
  if (eepromVersion != EEPROM_VERSION_BYTE) {
    Serial.printf("Got EEPROM version: 0x%0X, expected: 0x%0X\n\r", eepromVersion, EEPROM_VERSION_BYTE);
    Serial.println("Writing EEPROM version...");
    EEPROM.put(0, EEPROM_VERSION_BYTE);
    EEPROM.put(1, config);
    EEPROM.commit();
  } else {
    Serial.printf("Got EEPROM version: 0x%0X\n\r", eepromVersion);
    EEPROM.get(1, config);
    Serial.printf("Got config:\n\r");
    Serial.printf("  modbusBaudrate: %u\n\r", config.modbusBaudrate);
    Serial.printf("  modbusConfig: %u\n\r", config.modbusConfig);
    Serial.printf("  modbusSlaveID: %u\n\r", config.modbusSlaveID);
    Serial.printf("  modbus120Rterm: %u\n\r", config.modbus120Rterm);
    Serial.printf("  heaterKp: %.2f\n\r", config.heaterKp);
    Serial.printf("  heaterKi: %.2f\n\r", config.heaterKi);
    Serial.printf("  heaterKd: %.2f\n\r", config.heaterKd);
    Serial.printf("  heaterMaxI: %.2f\n\r", config.heaterMaxI);
    Serial.printf("  heaterSetpointC: %.2f\n\r", config.heaterSetpointC);
    Serial.printf("  heaterMinAmbientDeltaC: %.2f\n\r", config.heaterMinAmbientDeltaC);
    Serial.printf("  o2CalibrationOffset: %.2f\n\r", config.o2CalibrationOffset);
    Serial.printf("  o2CalibrationScale: %.2f\n\r", config.o2CalibrationScale);
    Serial.printf("  co2CalibrationOffset: %d\n\r", config.co2CalibrationOffset);
    Serial.printf("  co2CalibrationScale: %.2f\n\r", config.co2CalibrationScale);
    Serial.printf("  ntcAmbOffsetC: %.2f\n\r", config.ntcAmbOffsetC);
    Serial.printf("  ntcAmbScale: %.2f\n\r", config.ntcAmbScale);
    Serial.printf("  ntcHeatOffsetC: %.2f\n\r", config.ntcHeatOffsetC);
    Serial.printf("  ntcHeatScale: %.2f\n\r", config.ntcHeatScale);
  }

  uint8_t wdtCount = 0;
  if (wdtResetOccurred()) {
    config.wdtTimerResetCounter++;
    if ((config.wdtTimerResetCounter >255)) {
      wdtCount = 255;
    } else wdtCount = (uint8_t)config.wdtTimerResetCounter;
    setErrorState(STATUS_SYSTEM_bp, STATUS_SYSTEM_WDT_RESET_bm);
    EEPROM.put(1, config);
    EEPROM.commit();
  }
  setErrorState(STATUS_WDT_RESETS_bp, wdtCount);
  Serial.printf("Reset reason: %s\n\r", resetReason());

  lastCommittedHeaterSetpointC = config.heaterSetpointC;
  EEPROM.setCommitASAP(false);

  // Initialize RS-485 bus termination from EEPROM config (off by default)
  config.modbus120Rterm = config.modbus120Rterm ? 1 : 0;
  pinMode(PIN_RS485_TERM, OUTPUT);
  digitalWrite(PIN_RS485_TERM, config.modbus120Rterm ? HIGH : LOW);

  Serial.println("O2-CO2 Gas Analyser Starting...");

  // Analog init
  analogReference(AR_EXTERNAL);
  analogReadResolution(12);
  ntcAmb.begin();
  ntcHeat.begin();
  ntcAmb.setOffset(config.ntcAmbOffsetC);
  ntcAmb.setScale(config.ntcAmbScale);  
  ntcHeat.setOffset(config.ntcHeatOffsetC);
  ntcHeat.setScale(config.ntcHeatScale);
  ntcAmb.enableMovingAverage(NTC_MOVING_AVERAGE_SAMPLES);
  ntcAmb.enableOversampling(NTC_OVERSAMPLING_SAMPLES);
  ntcHeat.enableMovingAverage(NTC_MOVING_AVERAGE_SAMPLES);
  ntcHeat.enableOversampling(NTC_OVERSAMPLING_SAMPLES);

  // O2 sensor init
  O2.begin();
  O2.setZeroCalibration(config.o2CalibrationOffset);
  O2.setSpanCalibration(config.o2CalibrationScale);

  Serial.printf("O2 sensor zero calibration: %.2f\n\r", O2.getZeroCalibration());
  Serial.printf("O2 sensor span calibration: %.2f\n\r", O2.getSpanCalibration());
  Serial.printf("O2: %.2f\n\r", O2.readO2());

  // CO2 sensor init
  CO2.begin();
  CO2.setCalibrationOffset(config.co2CalibrationOffset);
  CO2.setCalibrationScale(config.co2CalibrationScale);

  // SHT4x init
  Wire.begin();
  sht.begin(Wire, SHT40_I2C_ADDR_44);
  Serial.println("Initialising SHT4x sensor...");
  const uint8_t SHT_INIT_ATTEMPTS = 5;
  uint32_t serialNumber = 0;
  uint16_t error = 0;
  for (uint8_t attempt = 1; attempt <= SHT_INIT_ATTEMPTS; attempt++) {
    sht.softReset();
    error = sht.serialNumber(serialNumber);
    if (error == 0) {
      break;
    }
    Serial.printf("SHT4x init attempt %u of %u failed\n\r", attempt, SHT_INIT_ATTEMPTS);
    delay(100);
    wdt_reset();
  }
  if (error) {
    char errorMessage[64];
    Serial.print("Error trying to execute serialNumber(): ");
    errorToString(error, errorMessage, sizeof errorMessage);
    Serial.println(errorMessage);
    setLED(LED_RED);
    // Reset and try again. A software reset does not set the WDT cause bit,
    // so the EEPROM reset counter is not incremented.
    for (uint8_t i = 0; i < 10; i++) {
      delay(100);
      wdt_reset();
    }
    NVIC_SystemReset();
  }
  Serial.print("  serialNumber: ");
  Serial.print(serialNumber);
  Serial.println();

  // Modbus init
  Serial.println("Initialising Modbus...");
  configToHolding();
  updateCalibrationTelemetry(false);
  modbus.configureHoldingRegisters(holding, NUM_HOLDING_REGISTERS);
  modbus.configureInputRegisters(input, NUM_INPUT_REGISTERS);

  modbus.begin(config.modbusSlaveID,config.modbusBaudrate, config.modbusConfig);
  
  // PID Control init
  Serial.println("Initialising PID controller...");
  heaterCtrl.begin(config.heaterKp, config.heaterKi, config.heaterKd, config.heaterSetpointC);
  heaterCtrl.setOutputLimits(0, 255);
  heaterCtrl.setIntegralLimits(-40, config.heaterMaxI);
  heaterCtrl.setSampleTime(500);
  heaterCtrl.setStaleDataDetection(0.1, 10000);
  heaterCtrl.setSafeValueLimits(0.0, 60.0);
  heaterCtrl.enable();
  heaterCtrl.setIterm(50.0); // Set inital Iterm to stop long wind up times when T is already close to setpoint

  systemState.state = STATE_TEMP_UNSTABLE;
  setErrorState(STATUS_HEATER_bp, STATUS_HEATER_TEMP_UNSTABLE_bm);

  updateLED();

  Serial.println("Initialisation complete.");
  uint8_t systemStatus = getErrorState(STATUS_SYSTEM_bp) | STATUS_SYSTEM_OK_bm;
  setErrorState(STATUS_SYSTEM_bp, systemStatus);
  
  slowLoopTimeStamp = millis();
  mediumLoopTimeStamp = millis();
  adcSampleTimeStamp = millis();
}


void loop() {
  // Fast loop - every cycle (no artificial gate; keeps Serial1 drained before t3.5 gaps)
  static bool eepromDirty = false;
  static uint32_t lastConfigSave_ts = 0;
  updateCalibrationTelemetry(eepromDirty);
  int FC = modbus.poll();
  if (FC > 0) {
    if (FC == 6 || FC == 16) {
      if (holdingToConfig()) {
        eepromDirty = true;
        calibrationStatus.setConfigSavePending(true);
      }
    }
  }
  if (eepromDirty && millis() - lastConfigSave_ts >= 5000) {
    lastConfigSave_ts = millis();
    eepromDirty = false;
    Serial.println("Saving config to EEPROM...");
    EEPROM.commit();
    lastCommittedHeaterSetpointC = config.heaterSetpointC;
    calibrationStatus.setConfigSavePending(false);
  }
  updateCalibrationTelemetry(eepromDirty);
  wdt_reset();
  updateLED();

  // ------------------------------------------------|

  static uint32_t lastCO2Reading_ts = 0;

  // Non-blocking ADC round-robin (1 analogRead ~= 50 us per loop pass)
  bool didWorkThisPass = false;
  if (millis() - adcSampleTimeStamp >= 10) {
    adcSampleTimeStamp = millis();
    static uint8_t adcChannel = 0;
    if (adcChannel == 0) {
      ntcHeat.sampleStep();
    } else if (adcChannel == 1) {
      ntcAmb.sampleStep();
    } else {
      O2.sampleStep(10);
    }
    adcChannel = (adcChannel + 1) % 3;
    didWorkThisPass = true;
  }

  // Medium loop - every 200ms -----------------------►►
  if (!didWorkThisPass && millis() - mediumLoopTimeStamp >= 200) {
    mediumLoopTimeStamp = millis();
    didWorkThisPass = true;

    // CO2 sensor management
    if (CO2.manage()) {
      lastCO2Reading_ts = millis();
    }

    // O2 sensor calibration management
    if (calibrationStatus.isRunning()
        && (calibrationStatus.operation == calibration_status::OP_O2_ZERO
            || calibrationStatus.operation == calibration_status::OP_O2_SPAN)) {
      if (O2.isCalibrating()) {
        systemState.state = STATE_CALIBRATING_O2;
        O2.manageCalibration();
      }
      if (!O2.isCalibrating()) {
        uint8_t error = O2.calibrationError();
        if (error == 0) {
          config.o2CalibrationOffset = O2.getZeroCalibration();
          config.o2CalibrationScale = O2.getSpanCalibration();
          EEPROM.put(1, config);
          EEPROM.commit();
          eepromDirty = false;
          lastCommittedHeaterSetpointC = config.heaterSetpointC;
          calibrationStatus.setConfigSavePending(false);
          calibrationStatus.finishO2(error, millis(), true);
          Serial.printf("O2 calibration complete, span coefficient: %.2f offset: %.2f\n\r", O2.getSpanCalibration(), O2.getZeroCalibration());
          Serial.println("Saved new values to non-volatile memory");
          systemState.state = STATE_NORMAL;
        } else {
          calibrationStatus.finishO2(error, millis(), false);
          const char *errorMessage[5] = {
            "success", "did not stabilise", "current below min",
            "current above max", "unknown error"
          };
          uint8_t messageError = error <= 4 ? error : 4;
          Serial.printf("O2 calibration error: %s\n\r", errorMessage[messageError]);
          systemState.state = STATE_ERROR;
        }
      }
    }
    updateCalibrationTelemetry(eepromDirty);
  }
  // ------------------------------------------------|

  // Staggered non-blocking 1000ms sensor update cycle (< 1 ms per pass)
  enum SlowPhase : uint8_t {
    SLOW_WAIT_CYCLE = 0,
    SLOW_HEATER,
    SLOW_AMBIENT,
    SLOW_SHT_CMD,
    SLOW_SHT_WAIT_READ,
    SLOW_O2,
    SLOW_CO2,
    SLOW_PUBLISH
  };
  static SlowPhase slowPhase = SLOW_WAIT_CYCLE;
  static uint32_t slowStepTimeStamp = 0;
  static uint32_t shtCmdTimeStamp = 0;

  if (!didWorkThisPass) {
    uint32_t nowMs = millis();
    switch (slowPhase) {
      case SLOW_WAIT_CYCLE:
        if (nowMs - slowLoopTimeStamp >= 1000) {
          slowLoopTimeStamp = nowMs;
          slowStepTimeStamp = nowMs;
          slowPhase = SLOW_HEATER;
        }
        break;
      case SLOW_HEATER:
        if (nowMs - slowStepTimeStamp >= 5) {
          updateHeaterTemp();
          heaterCtrl.update(modbusInputRegisters.heatTempC);
          slowStepTimeStamp = nowMs;
          slowPhase = SLOW_AMBIENT;
        }
        break;
      case SLOW_AMBIENT:
        if (nowMs - slowStepTimeStamp >= 5) {
          updateAmbientTemp();
          slowStepTimeStamp = nowMs;
          slowPhase = SLOW_SHT_CMD;
        }
        break;
      case SLOW_SHT_CMD:
        if (nowMs - slowStepTimeStamp >= 5) {
          if (startSHTmeasurement()) {
            shtCmdTimeStamp = nowMs;
            slowPhase = SLOW_SHT_WAIT_READ;
          } else {
            applySHTResult(true);
            slowStepTimeStamp = nowMs;
            slowPhase = SLOW_O2;
          }
        }
        break;
      case SLOW_SHT_WAIT_READ:
        if (nowMs - shtCmdTimeStamp >= 12) {
          bool ok = finishSHTmeasurement();
          applySHTResult(!ok);
          slowStepTimeStamp = nowMs;
          slowPhase = SLOW_O2;
        }
        break;
      case SLOW_O2:
        if (nowMs - slowStepTimeStamp >= 5) {
          updateO2();
          slowStepTimeStamp = nowMs;
          slowPhase = SLOW_CO2;
        }
        break;
      case SLOW_CO2:
        if (nowMs - slowStepTimeStamp >= 5) {
          updateCO2(lastCO2Reading_ts);
          slowStepTimeStamp = nowMs;
          slowPhase = SLOW_PUBLISH;
        }
        break;
      case SLOW_PUBLISH:
        if (nowMs - slowStepTimeStamp >= 5) {
          sensorsToInputs();
          updateCalibrationTelemetry(eepromDirty);
          slowStepTimeStamp = nowMs;
          slowPhase = SLOW_WAIT_CYCLE;
        }
        break;
    }
  }
  // ------------------------------------------------|
}

void setLED(uint32_t colour) {
  led.setPixelColor(0, colour);
  led.show();
}

void updateLED() {
  static uint32_t timeStamp = millis();
  static bool ledState = false;
  static uint32_t lastColour = 0xFFFFFFFFUL;

  if (systemState.state > 4) return;

  uint32_t targetColour = systemState.colour[systemState.state];
  uint32_t period = systemState.blinkHz[systemState.state] > 0 ? (500.0 / systemState.blinkHz[systemState.state]) : 0;
  if (period == 0) {
    if (!ledState || lastColour != targetColour) {
      ledState = true;
      lastColour = targetColour;
      setLED(targetColour);
    }
    return;
  }
  if (millis() - timeStamp >= period) {
    timeStamp = millis();
    ledState = !ledState;
    if (ledState) {
      lastColour = targetColour;
      setLED(targetColour);
    } else {
      lastColour = 0x000000;
      setLED(0x000000);
    }
  }
}

uint16_t serialConfigFromParts(uint8_t parity, uint8_t stopBits, uint8_t dataBits) {
  // Parity: 0 = None, 1 = Even, 2 = Odd, 3 = None
  // Stop bits: 0 = 1, 1 = 1, 2 = 1.5, 3 = 2
  // Data bits: 0 = 8, 5-8 = 5-8
  if (parity > 3 || stopBits > 3 || dataBits > 8 || (dataBits > 0 && dataBits < 5)) return SERIAL_8N1;
  if (parity == 0) parity = 3;
  if (stopBits == 0) stopBits = 1;
  if (dataBits == 0) dataBits = 8;
  return (parity & 0x03) | ((stopBits & 0x03) << 4) | ((dataBits & 0x0F) << 8);
}

void serialConfigToParts(uint16_t config, uint16_t &stopBits, uint16_t &parity, uint16_t &dataBits) {
  parity = config & 0x03;
  stopBits = (config >> 4) & 0x03;
  dataBits = (config >> 8) & 0x0F;
}

// Copy main config to holding register struct
void configToHolding() {
  modbusHoldingRegisters.modbusSlaveID = config.modbusSlaveID;
  modbusHoldingRegisters.modbusBaudrate = config.modbusBaudrate / 10;
  uint16_t dataBits;
  serialConfigToParts(config.modbusConfig, modbusHoldingRegisters.modbusStopBits, modbusHoldingRegisters.modbusParity, dataBits);
  modbusHoldingRegisters.modbus120Rterm = config.modbus120Rterm;
  modbusHoldingRegisters.heaterKp = config.heaterKp;
  modbusHoldingRegisters.heaterKi = config.heaterKi;
  modbusHoldingRegisters.heaterKd = config.heaterKd;
  modbusHoldingRegisters.heaterMaxI = config.heaterMaxI;
  modbusHoldingRegisters.heaterSetpointC = config.heaterSetpointC;
  modbusHoldingRegisters.heaterMinAmbientDeltaC = config.heaterMinAmbientDeltaC;

  modbusHoldingRegisters.O2SetZeroPoint = 0;
  modbusHoldingRegisters.O2SetXPoint = 0;
  modbusHoldingRegisters.CO2SetZeroPoint = 0;
  modbusHoldingRegisters.CO2SetXPoint = 0;

  // Update holding registers array
  memcpy(holding, &modbusHoldingRegisters, sizeof(modbusHoldingRegisters));
}

// Update main config from holding register struct
bool holdingToConfig() {
  bool configToSave = false;
  bool reinitModbus = false;
  bool serialConfigChanged = false;
  bool heaterSetpointChanged = false;
  ModbusHoldingRegisters temp;
  memcpy(&temp, holding, sizeof(temp));
  bool o2CalibrationBusy =
      calibrationStatus.isRunning()
      && (calibrationStatus.operation == calibration_status::OP_O2_ZERO
          || calibrationStatus.operation == calibration_status::OP_O2_SPAN);
  bool o2CalibrationRequested =
      temp.O2SetZeroPoint == 1
      || (temp.O2SetXPoint >= 10.0 && temp.O2SetXPoint <= 25.0);
  bool rejectHeaterMutations = o2CalibrationBusy || o2CalibrationRequested;

  // Modbus settings
  if (temp.modbusSlaveID != modbusHoldingRegisters.modbusSlaveID) {
    if (temp.modbusSlaveID > 1 && temp.modbusSlaveID < 247) {
      modbusHoldingRegisters.modbusSlaveID = temp.modbusSlaveID;
      config.modbusSlaveID = temp.modbusSlaveID;
      configToSave = true;
      reinitModbus = true;
      Serial.printf("Modbus slave ID changed to %u\n\r", temp.modbusSlaveID);
    }
  }
  if (temp.modbusBaudrate != modbusHoldingRegisters.modbusBaudrate) {
    if (   temp.modbusBaudrate == 960 // Baudrate stored as 1 tenth to fit inside uint16
        || temp.modbusBaudrate == 1920
        || temp.modbusBaudrate == 3840
        || temp.modbusBaudrate == 5760
        || temp.modbusBaudrate == 11520) {
      
      modbusHoldingRegisters.modbusBaudrate = temp.modbusBaudrate;
      config.modbusBaudrate = temp.modbusBaudrate * 10;
      configToSave = true;
      reinitModbus = true;
      Serial.printf("Modbus baudrate changed to %u\n\r", temp.modbusBaudrate * 10);
    }    
  }
  if (temp.modbusParity != modbusHoldingRegisters.modbusParity) {
    if (temp.modbusParity > 0 && temp.modbusParity < 4) {
      modbusHoldingRegisters.modbusParity = temp.modbusParity;
      serialConfigChanged = true;
      Serial.printf("Modbus parity changed to %u\n\r", temp.modbusParity);
    }
  }
  if (temp.modbusStopBits != modbusHoldingRegisters.modbusStopBits) {
    if (temp.modbusStopBits > 0 && temp.modbusStopBits < 4) {
      modbusHoldingRegisters.modbusStopBits = temp.modbusStopBits;
      serialConfigChanged = true;
      Serial.printf("Modbus stop bits changed to %u\n\r", temp.modbusStopBits);
    }
  }
  if (serialConfigChanged) {
    config.modbusConfig = serialConfigFromParts(modbusHoldingRegisters.modbusParity, modbusHoldingRegisters.modbusStopBits, 8);
    configToSave = true;
    reinitModbus = true;
    Serial.printf("Modbus config changed to %04X\n\r", config.modbusConfig);
  }
  if (temp.modbus120Rterm != modbusHoldingRegisters.modbus120Rterm) {
    if (temp.modbus120Rterm < 2) {
      modbusHoldingRegisters.modbus120Rterm = temp.modbus120Rterm;
      config.modbus120Rterm = temp.modbus120Rterm;
      digitalWrite(PIN_RS485_TERM, config.modbus120Rterm ? HIGH : LOW);
      configToSave = true;
      Serial.printf("Modbus 120R term changed to %s\n\r", temp.modbus120Rterm ? "terminated" : "un-terminated");
    }
  }

  // Heater settings
  if (!rejectHeaterMutations && temp.heaterKp != modbusHoldingRegisters.heaterKp) {
    if (temp.heaterKp > 0.0 && temp.heaterKp < 1000.0) {
      modbusHoldingRegisters.heaterKp = temp.heaterKp;
      config.heaterKp = temp.heaterKp;
      configToSave = true;
      Serial.printf("Heater Kp changed to %f\n\r", temp.heaterKp);
    }
  }
  if (!rejectHeaterMutations && temp.heaterKi != modbusHoldingRegisters.heaterKi) {
    if (temp.heaterKi > 0.0 && temp.heaterKi < 1000.0) {
      modbusHoldingRegisters.heaterKi = temp.heaterKi;
      config.heaterKi = temp.heaterKi;
      configToSave = true;
      Serial.printf("Heater Ki changed to %f\n\r", temp.heaterKi);
    }
  }
  if (!rejectHeaterMutations && temp.heaterKd != modbusHoldingRegisters.heaterKd) {
    if (temp.heaterKd > 0.0 && temp.heaterKd < 1000.0) {
      modbusHoldingRegisters.heaterKd = temp.heaterKd;
      config.heaterKd = temp.heaterKd;
      configToSave = true;
      Serial.printf("Heater Kd changed to %f\n\r", temp.heaterKd);
    }
  }
  if (!rejectHeaterMutations && temp.heaterMaxI != modbusHoldingRegisters.heaterMaxI) {
    if (temp.heaterMaxI > 0.0 && temp.heaterMaxI < 255.0) {
      modbusHoldingRegisters.heaterMaxI = temp.heaterMaxI;
      config.heaterMaxI = temp.heaterMaxI;
      configToSave = true;
      Serial.printf("Heater max I changed to %f\n\r", temp.heaterMaxI);
    }
  }
  if (!rejectHeaterMutations && temp.heaterSetpointC != modbusHoldingRegisters.heaterSetpointC) {
    if (temp.heaterSetpointC >= 20.0 && temp.heaterSetpointC <= 50.0) {
      modbusHoldingRegisters.heaterSetpointC = temp.heaterSetpointC;
      config.heaterSetpointC = temp.heaterSetpointC;
      configToSave = true;
      heaterSetpointChanged = true;
      heaterCtrl.setpoint(config.heaterSetpointC);
      Serial.printf("Heater setpoint changed to %f\n\r", temp.heaterSetpointC);  
    }
  }
  if (!rejectHeaterMutations
      && temp.heaterMinAmbientDeltaC != modbusHoldingRegisters.heaterMinAmbientDeltaC) {
    if (temp.heaterMinAmbientDeltaC >= 0.0 && temp.heaterMinAmbientDeltaC <= 20.0) {
      modbusHoldingRegisters.heaterMinAmbientDeltaC = temp.heaterMinAmbientDeltaC;
      config.heaterMinAmbientDeltaC = temp.heaterMinAmbientDeltaC;
      configToSave = true;
      Serial.printf("Heater min ambient delta changed to %f\n\r", temp.heaterMinAmbientDeltaC);
    }
  }

  // Calibration commands are one-shot. While a command is active, ignore new
  // calibration requests so they cannot replace its observable result.
  if (!calibrationStatus.isRunning()) {
    if (temp.O2SetZeroPoint == 1) {
      if (O2.startZeroCalibration(modbusInputRegisters.gasTempC)
          && calibrationStatus.begin(calibration_status::OP_O2_ZERO, millis())) {
        Serial.println("Start O2 zero point calibration");
      }
    } else if (temp.O2SetXPoint >= 10.0 && temp.O2SetXPoint <= 25.0) {
      if (O2.startSpanCalibration(temp.O2SetXPoint, modbusInputRegisters.gasTempC)
          && calibrationStatus.begin(calibration_status::OP_O2_SPAN, millis())) {
        Serial.println("Start O2 high point calibration");
      }
    } else if (temp.CO2SetZeroPoint > 0 && temp.CO2SetZeroPoint < 5000) {
      if (calibrationStatus.begin(calibration_status::OP_CO2_ZERO, millis())) {
        int32_t requestedOffset = static_cast<int32_t>(temp.CO2SetZeroPoint)
                                  - static_cast<int32_t>(CO2.CO2());
        bool applied = CO2.setCalibrationOffset(requestedOffset);
        calibrationStatus.finish(
            applied,
            applied ? calibration_status::ERROR_NONE : calibration_status::ERROR_UNKNOWN,
            millis());
        Serial.println(applied ? "Start CO2 zero point calibration"
                               : "CO2 zero point calibration failed");
      }
    } else if (temp.CO2SetXPoint >= 300.0 && temp.CO2SetXPoint <= 50000.0) {
      if (calibrationStatus.begin(calibration_status::OP_CO2_SPAN, millis())) {
        calibrationStatus.finish(false, calibration_status::ERROR_UNSUPPORTED, millis());
        Serial.println("CO2 span calibration is unsupported");
      }
    } else if (heaterSetpointChanged
               && calibrationStatus.begin(calibration_status::OP_HEATER, millis())) {
      calibrationStatus.finish(true, calibration_status::ERROR_NONE, millis());
    }
  }

  // Rewrite holding registers array with new (sanitised values)
  memcpy(holding, &modbusHoldingRegisters, sizeof(modbusHoldingRegisters));

  if (reinitModbus) {
    modbus.begin(config.modbusSlaveID, config.modbusBaudrate, config.modbusConfig);
  }

  if (configToSave) {
    EEPROM.put(1, config);
    return true;
  } else {
    return false;
  }
}

void sensorsToInputs() {
  memcpy(input, &modbusInputRegisters, sizeof(modbusInputRegisters));
}

void updateCalibrationTelemetry(bool configSavePending) {
  calibrationStatus.updateElapsed(millis());
  calibrationStatus.setConfigSavePending(configSavePending);
  modbusInputRegisters.calibrationMagic = 0xCA01;
  modbusInputRegisters.calibrationState = calibrationStatus.state;
  modbusInputRegisters.calibrationError = calibrationStatus.error;
  modbusInputRegisters.calibrationOperation = calibrationStatus.operation;
  modbusInputRegisters.calibrationSequence = calibrationStatus.sequence;
  modbusInputRegisters.calibrationFlags = calibrationStatus.flags;
  modbusInputRegisters.calibrationElapsedMs = calibrationStatus.elapsedMs;
  modbusInputRegisters.o2CalibrationOffset = O2.getZeroCalibration();
  modbusInputRegisters.o2CalibrationScale = O2.getSpanCalibration();
  modbusInputRegisters.co2CalibrationOffset = static_cast<float>(CO2.getCalibrationOffset());
  modbusInputRegisters.co2CalibrationScale = CO2.getCalibrationScale();
  modbusInputRegisters.activeHeaterSetpointC = config.heaterSetpointC;
  modbusInputRegisters.committedHeaterSetpointC = lastCommittedHeaterSetpointC;

  const uint16_t *registers = reinterpret_cast<const uint16_t *>(&modbusInputRegisters);
  memcpy(input + 18, registers + 18, (NUM_INPUT_REGISTERS - 18) * sizeof(uint16_t));
}

float vapourPressure(float temperatureC, float relativeHumidity) {
  // Saturation vapour pressure (Pa)
  float es = 610.94f * expf((17.625f * temperatureC) / (temperatureC + 243.04f));

  // Actual vapour pressure (Pa)
  return (relativeHumidity / 100.0f) * es;
}

float absoluteHumidity(float temperatureC, float vapourPressure) {
  return (vapourPressure * 1000.0f) / (461.5f * (temperatureC + 273.15f));
}

void setErrorState(uint8_t statusItem_bp, uint8_t errorCode_bm) {
  if (statusItem_bp > 31) return;
  uint32_t statusBits = errorCode_bm << (statusItem_bp);
  modbusHoldingRegisters.status &= ~(0x0F << statusItem_bp); // Clear existing bits
  modbusHoldingRegisters.status |= statusBits;
  memcpy(holding, &modbusHoldingRegisters.status, sizeof(uint32_t));
}

uint8_t getErrorState(uint8_t statusItem_bp) {
  memcpy(&modbusHoldingRegisters.status, holding, sizeof(uint32_t));
  if (statusItem_bp > 31) return 0;
  return (modbusHoldingRegisters.status >> statusItem_bp) & 0x0F;
}

bool startSHTmeasurement() {
  uint8_t cmdBuf[6] = {0};
  SensirionI2CTxFrame txFrame = SensirionI2CTxFrame::createWithUInt8Command(
      SHT4X_MEASURE_HIGH_PRECISION_TICKS_CMD_ID, cmdBuf, sizeof(cmdBuf));
  uint16_t error = SensirionI2CCommunication::sendFrame(SHT40_I2C_ADDR_44, txFrame, Wire);
  return (error == NoError);
}

bool finishSHTmeasurement() {
  uint8_t rxBuf[6] = {0};
  SensirionI2CRxFrame rxFrame(rxBuf, sizeof(rxBuf));
  uint16_t error = SensirionI2CCommunication::receiveFrame(SHT40_I2C_ADDR_44, sizeof(rxBuf), rxFrame, Wire);
  if (error != NoError) {
    return false;
  }
  uint16_t tempTicks = 0;
  uint16_t humiTicks = 0;
  error |= rxFrame.getUInt16(tempTicks);
  error |= rxFrame.getUInt16(humiTicks);
  if (error != NoError) {
    return false;
  }
  modbusInputRegisters.gasTempC = SensirionI2cSht4x::signalTemperature(tempTicks);
  modbusInputRegisters.gasRH = SensirionI2cSht4x::signalHumidity(humiTicks);
  return true;
}

void applySHTResult(bool hasError) {
  static bool sensorError = false;
  bool prevSensorError = sensorError;
  if (hasError) {
    setErrorState(STATUS_GAS_TEMP_HUMIDITY_bp, STATUS_GAS_TEMP_HUMIDITY_SENOSR_ERROR_bm);
    sensorError = true;
  } else {
    setErrorState(STATUS_GAS_TEMP_HUMIDITY_bp, STATUS_GAS_TEMP_HUMIDITY_OK_bm);
    sensorError = false;
    modbusInputRegisters.gasVP = vapourPressure(modbusInputRegisters.gasTempC, modbusInputRegisters.gasRH);
    modbusInputRegisters.gasAH = absoluteHumidity(modbusInputRegisters.gasTempC, modbusInputRegisters.gasVP);
  }

  if (sensorError) {
    systemState.state = STATE_ERROR;
  } else if (prevSensorError && systemState.state != STATE_CALIBRATING_O2) {
    systemState.state = STATE_NORMAL;
  }
}
bool updateAmbientTemp() {
  static bool sensorError = false;
  bool prevSensorError = sensorError;
  float temperature = ntcAmb.temperature();
  if (isnan(temperature)) {
    setErrorState(STATUS_AMB_TEMP_bp, STATUS_AMB_TEMP_SENSOR_ERROR_bm);
    sensorError = true;
  } else {
    setErrorState(STATUS_AMB_TEMP_bp, STATUS_AMB_TEMP_OK_bm);
    sensorError = false;
  }
  modbusInputRegisters.ambTempC = temperature;

  if (sensorError) {
    systemState.state = STATE_ERROR;
    return false;
  } else if (prevSensorError && systemState.state != STATE_CALIBRATING_O2) {
    systemState.state = STATE_NORMAL;
  }
  return true;
}
bool updateHeaterTemp() {
  static bool sensorError = false;
  bool prevSensorError = sensorError;

  static uint32_t stableCount = 0;
  bool wasUnstable = stableCount < 5 ? true : false;

  float temperature = ntcHeat.temperature();
  
  if (isnan(temperature)) {
    setErrorState(STATUS_HEATER_bp, STATUS_HEATER_SENSOR_ERROR_bm);
    sensorError = true;
  } else if (abs(temperature - heaterCtrl.getSetpoint()) > 0.2) {
    setErrorState(STATUS_HEATER_bp, STATUS_HEATER_TEMP_UNSTABLE_bm);
    systemState.state = STATE_TEMP_UNSTABLE;
    stableCount = 0;
    sensorError = false;
  } else {
    stableCount++;
    if (stableCount >= 5) {
      setErrorState(STATUS_HEATER_bp, STATUS_HEATER_OK_bm);
    } else setErrorState(STATUS_HEATER_bp, STATUS_HEATER_TEMP_UNSTABLE_bm);
    sensorError = false;
  }
  modbusInputRegisters.heatTempC = temperature;

  if (sensorError) {
    systemState.state = STATE_ERROR;
    return false;
  } else if ((prevSensorError || wasUnstable) && stableCount >= 5 && systemState.state != STATE_CALIBRATING_O2) {
    systemState.state = STATE_NORMAL;
  }
  return true;
}
bool updateO2() {
  static bool sensorError = false;
  bool prevSensorError = sensorError;

  modbusInputRegisters.O2percent = O2.readO2(modbusInputRegisters.gasTempC);
  if (modbusInputRegisters.O2percent < 1.0 || isnan(modbusInputRegisters.O2percent)) {
    modbusInputRegisters.O2percent = 0.0;
    setErrorState(STATUS_O2_SENSOR_bp, STATUS_O2_SENSOR_NOT_CONNECTED_bm);
    sensorError = true;
  }
  else if (modbusInputRegisters.O2percent > 25.0) {
    setErrorState(STATUS_O2_SENSOR_bp, STATUS_O2_SENSOR_TOO_HIGH_bm);
    sensorError = true;
  }
  else {
    setErrorState(STATUS_O2_SENSOR_bp, STATUS_O2_SENSOR_OK_bm);
    sensorError = false;
  }

  if (sensorError) {
    systemState.state = STATE_ERROR;
    return false;
  } else if (prevSensorError && systemState.state != STATE_CALIBRATING_O2) {
    systemState.state = STATE_NORMAL;
  }
  return true;
}
bool updateCO2(uint32_t lastReading_ts) {
  static bool sensorError = false;
  bool prevSensorError = sensorError;

  if (!CO2.hasReading() || millis() - lastReading_ts > CO2_MAX_DATA_AGE_MS) {
    setErrorState(STATUS_CO2_SENSOR_bp, STATUS_CO2_SENSOR_NOT_CONNECTED_bm);
    sensorError = true;
  } else if (isnan(CO2.CO2())) {
    setErrorState(STATUS_CO2_SENSOR_bp, STATUS_CO2_SENSOR_ERROR_bm);
    sensorError = true;
  }else {
    setErrorState(STATUS_CO2_SENSOR_bp, STATUS_CO2_SENSOR_OK_bm);
    sensorError = false;
  }

  if (sensorError) {
    modbusInputRegisters.CO2ppm = 0;
    modbusInputRegisters.CO2percent = 0.0;
    systemState.state = STATE_ERROR;
    return false;
  } else if (prevSensorError && systemState.state != STATE_CALIBRATING_O2) {
    systemState.state = STATE_NORMAL;
  }
  modbusInputRegisters.CO2ppm = CO2.CO2();
  modbusInputRegisters.CO2percent = modbusInputRegisters.CO2ppm / 10000.0;
  return true;
}