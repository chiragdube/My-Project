// ======================================================
// RF Alarm System V1.0
//
// MCU : ATmega328P @ 8MHz
// RF  : SRX882 + EV1527
//
// Author : Chirag Dube
//
// PART-1
// ======================================================

#include <RCSwitch.h>
#include <EEPROM.h>

// ======================================================
// PIN DEFINITIONS
// ======================================================
#define PIN_RF_RX         2
#define PIN_BUZZER        3
#define PIN_LEARN_BTN     5
#define PIN_ARM_LED       6
#define PIN_SIREN         7
#define PIN_BATT_LED      8
#define PIN_BATT_ST       9
#define PIN_DISARM_LED    12

// ======================================================
// EEPROM LAYOUT
// ======================================================
#define EEPROM_REMOTE1_ADDR     0
#define EEPROM_REMOTE2_ADDR     4
#define EEPROM_SENSOR1_ADDR     10
#define EEPROM_SENSOR2_ADDR     14
#define EEPROM_SENSOR3_ADDR     18
#define EEPROM_SENSOR4_ADDR     22
#define EEPROM_SENSOR5_ADDR     26
#define EEPROM_SENSOR6_ADDR     30
#define EEPROM_SENSOR7_ADDR     34
#define EEPROM_SENSOR8_ADDR     38
#define EEPROM_SENSOR9_ADDR     42
#define EEPROM_SENSOR10_ADDR    46
#define EEPROM_SYSTEM_STATE     80
#define EEPROM_MARKER_ADDR      100

// ======================================================
// CONSTANTS
// ======================================================
#define EMPTY_SLOT             0xFFFFFFFFUL
#define EEPROM_MARKER_VALUE    0xA5A55A5AUL
#define MULTI_PRESS_TIMEOUT    2000UL
#define PAIR_TIMEOUT_MS        10000UL
#define DELETE_HOLD_MS         3000UL
#define FACTORY_RESET_MS       10000UL
#define EXIT_DELAY_SEC         10
#define RF_DUPLICATE_MS        150UL

// ======================================================
// SLOT TABLE
// ======================================================
const uint16_t slotAddress[12] =
{
  0,
  4,

  10,
  14,
  18,
  22,
  26,
  30,
  34,
  38,
  42,
  46
};

const char* slotName[12] =
{
  "Remote1",
  "Remote2",

  "Sensor1",
  "Sensor2",
  "Sensor3",
  "Sensor4",
  "Sensor5",
  "Sensor6",
  "Sensor7",
  "Sensor8",
  "Sensor9",
  "Sensor10"
};

// ======================================================
// SYSTEM STATES
// ======================================================
enum SystemState
{
  DISARMED,
  EXIT_DELAY,
  ARMED,
  ALARM_STATE
};

// ======================================================
// GLOBAL OBJECTS
// ======================================================
RCSwitch rf = RCSwitch();

// ======================================================
// GLOBAL VARIABLES
// ======================================================
SystemState systemState = DISARMED;

// Beep pattern
int SBeepDaley = 100;
int LBeepDaley = 800;

// Learn System
uint8_t pressCount = 0;
bool waitingMultiPress = false;
unsigned long lastPressTime = 0;
bool pairMode = false;
bool slotSelected = false;
uint8_t selectedSlot = 0;
unsigned long pairStartTime = 0;

// Button Hold
bool holdActive = false;
unsigned long holdStart = 0;

// RF
uint32_t lastRFCode = 0;
unsigned long lastRFTime = 0;

// Alarm
bool sirenAcknowledged = false;
uint32_t lastTriggeredSensor = 0;

// Pair Mode
unsigned long pairBlinkTimer = 0;
bool pairBlinkState = false;

// Sensor Floor Filter
uint32_t lastSensorCode = 0;
unsigned long lastSensorTime = 0;

#define SENSOR_RETRIGGER_BLOCK_MS 5000UL

// Debounce delay
unsigned long buttonIgnoreUntil = 0;

// ======================================================
// EEPROM HELPERS
// ======================================================
void writeLongEEPROM(int address, uint32_t value)
{
  uint32_t oldValue;
  EEPROM.get(address, oldValue);

  if(oldValue != value)
  {
    EEPROM.put(address, value);
  }
}

uint32_t readLongEEPROM(int address)
{
  uint32_t value;
  EEPROM.get(address, value);
  return value;
}

// ======================================================
// BUZZER
// ======================================================
void buzzerOn()
{
  digitalWrite(PIN_BUZZER, HIGH);
}

void buzzerOff()
{
  digitalWrite(PIN_BUZZER, LOW);
}

void beep(uint8_t count)
{
  for(uint8_t i = 0; i < count; i++)
  {
    buzzerOn();
    delay(SBeepDaley);
    buzzerOff();
    delay(SBeepDaley);
  }
}

void longBeep()
{
  buzzerOn();
  delay(LBeepDaley);
  buzzerOff();
}

// ======================================================
// SIREN
// ======================================================
void sirenOn()
{
  digitalWrite(PIN_SIREN, HIGH);
}

void sirenOff()
{
  digitalWrite(PIN_SIREN, LOW);
}

// ======================================================
// EEPROM INITIALIZATION
// ======================================================
void initializeEEPROM()
{
  uint32_t marker;

  EEPROM.get(EEPROM_MARKER_ADDR, marker);

  if(marker == EEPROM_MARKER_VALUE)
  {
    Serial.println(F("EEPROM Already Initialized"));
    return;
  }

  Serial.println(F("Initializing EEPROM"));

  for(uint8_t i = 0; i < 12; i++)
  {
    writeLongEEPROM(slotAddress[i], EMPTY_SLOT);
  }

  EEPROM.update(EEPROM_SYSTEM_STATE, DISARMED);
  EEPROM.put(EEPROM_MARKER_ADDR, EEPROM_MARKER_VALUE);

  Serial.println(F("EEPROM Init Done"));
}

// ======================================================
// SYSTEM STATE SAVE
// ======================================================
void saveSystemState(SystemState state)
{
  EEPROM.update(EEPROM_SYSTEM_STATE, (uint8_t)state);
}

// ======================================================
// RESTORE STATE
// ======================================================
void restoreSystemState()
{
  uint8_t state;

  state = EEPROM.read(EEPROM_SYSTEM_STATE);

  switch(state)
  {
    case ARMED:

      systemState = ARMED;
      digitalWrite(PIN_ARM_LED, HIGH);
      digitalWrite(PIN_DISARM_LED, LOW);
      Serial.println(F("Restore ARMED"));
      break;

    case ALARM_STATE:

      systemState = ALARM_STATE;
      sirenOn();
      Serial.println(F("Restore ALARM"));
      break;

    default:

      systemState = DISARMED;
      digitalWrite(PIN_ARM_LED, LOW);
      digitalWrite(PIN_DISARM_LED, HIGH);
      Serial.println(F("Restore DISARMED"));
      break;
  }
}

// ======================================================
// SLOT SAVE
// ======================================================
void saveSlot(uint8_t slot, uint32_t value)
{
  uint16_t addr = slotAddress[slot - 1];

  uint32_t oldValue = readLongEEPROM(addr);

  writeLongEEPROM(addr, value);

  Serial.print(F("Saved -> "));
  Serial.println(
  slotName[slot - 1]
  );

  if(oldValue == EMPTY_SLOT)
  {
    beep(2);
  }
  else
  {
    beep(3);
  }

  pairMode = false;
  slotSelected = false;
}

// ======================================================
// DELETE SLOT
// ======================================================
void deleteSelectedSlot()
{
  if(!slotSelected)
    return;

  uint16_t addr = slotAddress[selectedSlot - 1];

  writeLongEEPROM(addr, EMPTY_SLOT);

  Serial.print(F("Deleted -> "));
  Serial.println(
  slotName[selectedSlot - 1]
  );

  beep(4);

  pairMode = false;
  slotSelected = false;
  selectedSlot = 0;
  pressCount = 0;
  waitingMultiPress = false;
  holdActive = false;

  buttonIgnoreUntil = millis() + 1500;
}

// ======================================================
// FACTORY RESET
// ======================================================
void factoryReset()
{
  selectedSlot = 0;
  pressCount = 0;
  waitingMultiPress = false;
  holdActive = false;

  buttonIgnoreUntil = millis() + 1500;

  Serial.println(F("FACTORY RESET"));

  for(uint8_t i = 0; i < 12; i++)
  {
    writeLongEEPROM(
      slotAddress[i],
      EMPTY_SLOT
    );
  }

  EEPROM.update(EEPROM_SYSTEM_STATE, DISARMED);

  systemState = DISARMED;

  sirenOff();

  digitalWrite(PIN_ARM_LED, LOW);
  digitalWrite(PIN_DISARM_LED, HIGH);

  pairMode = false;
  slotSelected = false;

  beep(5);

  Serial.println(F("RESET DONE"));
}


// ======================================================
// LEARN BUTTON PROCESSING
// ======================================================
void processLearnButton()
{
  if(millis() < buttonIgnoreUntil)
  {
      return;
  }

  if(slotSelected)
  {
      return;
  }

  static bool lastState = HIGH;

  bool currentState = digitalRead(PIN_LEARN_BTN);

  if(lastState == HIGH && currentState == LOW)
  {
    pressCount++;
    waitingMultiPress = true;
    lastPressTime = millis();
    Serial.print(F("Press Count = "));
    Serial.println(pressCount);
  }

  lastState = currentState;
}

// ======================================================
// MULTI PRESS PROCESSING
// ======================================================
void processMultiPress()
{
  if(slotSelected)
    {
        return;
    }
    
  if(!waitingMultiPress)
    return;

  if(millis() - lastPressTime < MULTI_PRESS_TIMEOUT)
    return;

  waitingMultiPress = false;

  if(pressCount < 1 || pressCount > 12)
  {
    Serial.println(F("Invalid Slot"));
    longBeep();
    pressCount = 0;
    return;
  }

  selectedSlot = pressCount;
  slotSelected = true;
  pairMode = true;
  pairStartTime = millis();

  Serial.print(F("Selected Slot : "));
  Serial.println(slotName[selectedSlot - 1]);

  // Simple feedback
  beep(1);

  pressCount = 0;
}

// ======================================================
// DELETE SLOT HOLD
// ======================================================
void processDeleteHold()
{
  if(!slotSelected)
    return;

  bool buttonPressed = (digitalRead(PIN_LEARN_BTN) == LOW);

  if(buttonPressed && !holdActive)
  {
    Serial.println(F("DELETE HOLD START"));
    holdActive = true;
    holdStart = millis();
  }

  if(!buttonPressed)
  {
    holdActive = false;
    return;
  }

  if(buttonPressed && holdActive)
  {
    Serial.print(F("Hold ms = "));
    Serial.println(millis() - holdStart);
  }

  if(millis() - holdStart >= DELETE_HOLD_MS)
  {
    Serial.println(F("DELETE SLOT"));
    deleteSelectedSlot();
    holdActive = false;
  }
  return;
}

// ======================================================
// FACTORY RESET HOLD
// ======================================================
void processFactoryReset()
{
  static bool resetActive = false;
  static unsigned long resetStart = 0;

  // Factory reset only when NO slot selected
  if(slotSelected)
  {
    resetActive = false;
    return;
  }

  bool buttonPressed = (digitalRead(PIN_LEARN_BTN) == LOW);

  if(buttonPressed && !resetActive)
  {
    resetActive = true;
    resetStart = millis();
    //Serial.println(F("Factory Reset Timer Started"));
  }

  if(!buttonPressed)
  {
    resetActive = false;
    return;
  }

  if(millis() - resetStart >= FACTORY_RESET_MS)
  {
    factoryReset();
    resetActive = false;
  }
}

// ======================================================
// PAIR TIMEOUT
// ======================================================
void processPairTimeout()
{
  if(!pairMode)
    return;

  if(millis() - pairStartTime < PAIR_TIMEOUT_MS)
    return;

  pairMode = false;
  slotSelected = false;

  Serial.println(F("Pair Timeout"));

  longBeep();
}

// ======================================================
// RF DUPLICATE FILTER
// ======================================================
bool isDuplicateRF(uint32_t code)
{
  if(code == lastRFCode)
  {
    if(millis() - lastRFTime < RF_DUPLICATE_MS)
    {
      return true;
    }
  }

  lastRFCode = code;
  lastRFTime = millis();
  return false;
}

// ======================================================
// RF LEARN PROCESSING
// ======================================================
void processRFLearning()
{
  if(!pairMode)
    return;

  if(!rf.available())
    return;

  uint32_t code = rf.getReceivedValue();

  rf.resetAvailable();

  if(code == 0)
    return;

  if(code == 16777215UL)
    return;

  if(isDuplicateRF(code))
    return;

  Serial.println();
  Serial.println(F("RF LEARN"));
  Serial.print(F("Code = "));
  Serial.println(code);

  // Remote Slots
  if(selectedSlot <= 2)
  {
    uint32_t baseID = code & 0xFFFFF0;
    Serial.print(F("Base ID = "));
    Serial.println(baseID);
    saveSlot(selectedSlot, baseID);
  }

  // Sensor Slots

  else
  {
    saveSlot(selectedSlot, code);
  }
}

// ======================================================
// SLOT DUMP
// Useful for debugging
// ======================================================
void printAllSlots()
{
  Serial.println();
  Serial.println(F("===== EEPROM DATA ====="));

  for(uint8_t i = 0; i < 12; i++)
  {
    uint32_t value = readLongEEPROM(slotAddress[i]);

    Serial.print(slotName[i]);
    Serial.print(F(" = "));
    Serial.println(value);
  }

  Serial.println(F("======================="));
}

// ======================================================
// SETUP
// ======================================================
void setup()
{
  Serial.begin(9600);

  Serial.println();
  Serial.println(F("================================"));
  Serial.println(F(" CD Electronics - RF Alarm System V1.0 "));
  //Serial.println(F(" ATmega328P @ 8MHz "));
  Serial.println(F("================================"));

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_ARM_LED, OUTPUT);
  pinMode(PIN_DISARM_LED, OUTPUT);
  pinMode(PIN_SIREN, OUTPUT);
  pinMode(PIN_BATT_LED, OUTPUT);
  pinMode(PIN_BATT_ST, INPUT_PULLUP);
  pinMode(PIN_LEARN_BTN, INPUT_PULLUP);

  digitalWrite(PIN_ARM_LED, HIGH);
  digitalWrite(PIN_BATT_LED, HIGH);
  delay(2000);
  digitalWrite(PIN_ARM_LED, LOW);
  digitalWrite(PIN_BATT_LED, LOW);
  delay(1500);

  sirenOff();

  buzzerOff();

  initializeEEPROM();

  rf.enableReceive(digitalPinToInterrupt(PIN_RF_RX));

  restoreSystemState();

  printAllSlots();

  Serial.println(F("System Ready"));
}


// ======================================================
// REMOTE BUTTON DEFINITIONS
// ======================================================
#define REMOTE_ACK       1
#define REMOTE_ARM       4
#define REMOTE_DISARM    2
#define REMOTE_PANIC     8

// ======================================================
// EXIT DELAY
// ======================================================
unsigned long exitDelayStart = 0;
bool exitDelayActive = false;

// ======================================================
// ALARM FLASH
// ======================================================
unsigned long alarmBlinkTimer = 0;
bool alarmBlinkState = false;

// ======================================================
// BATTERY LED
// ======================================================
unsigned long battBlinkTimer = 0;
bool battBlinkState = false;

// ======================================================
// ARM SYSTEM
// ======================================================
void armSystem()
{
  if(systemState == ARMED)
    return;

  Serial.println(F("ARM COMMAND"));

  systemState = EXIT_DELAY;

  saveSystemState(EXIT_DELAY);

  exitDelayStart = millis();

  exitDelayActive = true;

  beep(1);
}

// ======================================================
// DISARM SYSTEM
// ======================================================
void disarmSystem()
{
  Serial.println(F("DISARM COMMAND"));

  sirenOff();

  systemState = DISARMED;

  saveSystemState(DISARMED);

  exitDelayActive = false;

  sirenAcknowledged = false;

  lastTriggeredSensor = 0;

  digitalWrite(PIN_ARM_LED, LOW);

  digitalWrite(PIN_DISARM_LED, HIGH);

  beep(2);
}

// ======================================================
// PANIC
// ======================================================
void panicAlarm()
{
  Serial.println(F("PANIC ACTIVATED"));

  systemState = ALARM_STATE;

  saveSystemState(ALARM_STATE);

  sirenOn();

  beep(3);
}

// ======================================================
// ACKNOWLEDGE
// ======================================================
void acknowledgeAlarm()
{
  if(systemState != ALARM_STATE)
    return;

  if(lastTriggeredSensor == 0)
    return;

  Serial.println(F("ALARM ACKNOWLEDGED"));

  sirenOff();

  sirenAcknowledged = true;

  beep(1);
}

// ======================================================
// START SENSOR ALARM
// ======================================================
void triggerSensorAlarm(uint32_t sensorCode)
{
  if(systemState != ARMED)
    return;

  if(sirenAcknowledged)
  {
    if(sensorCode == lastTriggeredSensor)
    {
      return;
    }
  }

  Serial.println(F("SENSOR ALARM"));
  beep(2);

  Serial.print(F("Sensor Code : "));
  Serial.println(sensorCode);

  lastTriggeredSensor = sensorCode;

  sirenAcknowledged = false;

  systemState = ALARM_STATE;

  saveSystemState(ALARM_STATE);

  sirenOn();
}

// ======================================================
// PROCESS EXIT DELAY
// ======================================================
void processExitDelay()
{
  static uint32_t lastPrint = 0;

  if(!exitDelayActive)
    return;

  if(millis() - lastPrint > 1000)
  {
    lastPrint = millis();

    uint32_t remaining = EXIT_DELAY_SEC - ((millis() - exitDelayStart) / 1000);

    Serial.print(F("Delay: "));
    Serial.println(remaining);
  }

  if(!exitDelayActive)
    return;

  if(millis() - exitDelayStart >= (EXIT_DELAY_SEC * 1000UL))
  {
    exitDelayActive = false;

    systemState = ARMED;

    saveSystemState(ARMED);

    Serial.println(F("SYSTEM ARMED"));

    beep(2);
  }
}

// ======================================================
// FIND REMOTE MATCH
// ======================================================
bool isRemoteMatch(uint32_t code)
{
  uint32_t baseID = code & 0xFFFFF0;

  uint32_t remote1 = readLongEEPROM(EEPROM_REMOTE1_ADDR);

  uint32_t remote2 = readLongEEPROM(EEPROM_REMOTE2_ADDR);

  if(baseID == remote1)
    return true;

  if(baseID == remote2)
    return true;

  return false;
}

// ======================================================
// FIND SENSOR MATCH
// ======================================================
bool isSensorMatch(uint32_t code)
{
  for(uint8_t i = 2;i < 12; i++)
  {
    uint32_t value =
      readLongEEPROM(slotAddress[i]);

    if(value == EMPTY_SLOT)
      continue;

    if(value == code)
      return true;
  }

  return false;
}

// ======================================================
// PROCESS REMOTE COMMAND
// ======================================================
void processRemoteCommand(uint32_t code)
{
  uint8_t button = code & 0x0F;

  Serial.print(F("Remote Button = "));
  Serial.println(button);

  switch(button)
  {
    case REMOTE_ARM:

      armSystem();
      break;

    case REMOTE_DISARM:

      disarmSystem();
      break;

    case REMOTE_PANIC:

      panicAlarm();
      break;

    case REMOTE_ACK:

      acknowledgeAlarm();
      break;
  }
}

// ======================================================
// RF NORMAL PROCESSING
// ======================================================
void processRF()
{
  if(pairMode)
    return;

  if(!rf.available())
    return;

  uint32_t code = rf.getReceivedValue();

  rf.resetAvailable();

  if(code == 0)
    return;

  if(code == 16777215UL)
    return;

  if(isDuplicateRF(code))
    return;

  Serial.println();
  Serial.print(F("RF = "));
  Serial.println(code);

  // Check Remote
  if(isRemoteMatch(code))
  {
    Serial.println(F("REMOTE MATCH"));
    processRemoteCommand(code);
    return;
  }

  // Check Sensor
  if(isSensorMatch(code))
  {
    if(allowSensorTrigger(code))
    {
      Serial.println(F("SENSOR MATCH"));
      triggerSensorAlarm(code);
    }

    return;
  }
}

// ======================================================
// BATTERY STATUS
// LOW = Charger Connected
// HIGH = Battery Mode
// ======================================================
void processBattery()
{
  bool chargerConnected = (digitalRead(PIN_BATT_ST) == LOW);

  if(chargerConnected)
  {
    digitalWrite(PIN_BATT_LED,LOW);
  }
  else
  {
    if(millis() - battBlinkTimer > 1000)
    {
      battBlinkTimer = millis();
      battBlinkState = !battBlinkState;
      digitalWrite(PIN_BATT_LED, battBlinkState);
    }
  }
}

// ======================================================
// LED MANAGER
// ======================================================
void processLEDs()
{
  if(pairMode)
  {
    if(millis() - pairBlinkTimer > 150)
    {
      pairBlinkTimer = millis();
      pairBlinkState = !pairBlinkState;
      digitalWrite(PIN_ARM_LED, pairBlinkState);
    }

    digitalWrite(PIN_DISARM_LED, LOW);

    return;
  }

  switch(systemState)
  {
    case DISARMED:

      digitalWrite(PIN_ARM_LED, LOW);
      digitalWrite(PIN_DISARM_LED, HIGH);
      break;

    case EXIT_DELAY:

      if(millis() - alarmBlinkTimer > 300)
      {
        alarmBlinkTimer = millis();
        alarmBlinkState = !alarmBlinkState;
        digitalWrite( PIN_ARM_LED, alarmBlinkState);
      }

      digitalWrite( PIN_DISARM_LED, LOW);
      break;

    case ARMED:

      digitalWrite( PIN_ARM_LED, HIGH);
      digitalWrite(PIN_DISARM_LED, LOW);
      break;

    case ALARM_STATE:

        digitalWrite(PIN_ARM_LED, HIGH);
        digitalWrite(PIN_DISARM_LED, HIGH);
        break;
      }
}

bool allowSensorTrigger(uint32_t code)
{
  if(code == lastSensorCode)
  {
    if(millis() - lastSensorTime <
       SENSOR_RETRIGGER_BLOCK_MS)
    {
      return false;
    }
  }

  lastSensorCode = code;
  lastSensorTime = millis();
  return true;
}

// ======================================================
// MAIN LOOP
// ======================================================
void loop()
{
  processLearnButton();
  processMultiPress();
  processDeleteHold();
  processFactoryReset();
  processPairTimeout();
  processRFLearning();
  processRF();
  processExitDelay();
  processBattery();
  processLEDs();
}