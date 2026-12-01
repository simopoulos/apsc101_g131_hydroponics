/*
  Team 131 Automated Hydroponic Nutrient Balance System

  Stage order:
    0. Ready     : waits for the START button (or g in the Serial Monitor). While waiting,
                   the Serial Monitor test menu can run each pump / sensor on its own.
    1. Nutrients : read TDS, dose with the drum dispenser, mix, re-read, repeat
    2. pH        : measure pH, dose NaHCO3 if too acidic, mix, re-measure
    3. Capsule   : fill growth tank through the resin capsule, soak, return, compare TDS
    Gearbox / mixer: gearbox.ino works out the motor settings once at start-up,
                     then nutrients and pH call mixerRun() for each mixing period.

  Emergency stop: pressing the button on ESTOP_PIN ends the cycle in ANY stage.
    - the button sets a flag the instant it is pressed (interrupt)
    - every wait uses waitMs() instead of delay(), which stops the pumps, mixer and dispenser
      and returns false as soon as the button is pressed
    - each stage then returns, and loop() switches to STAGE_ESTOP
    - the system stays stopped until the Arduino is reset

  Every value to tune is in config.h; every pin is in pins.h.
  Libraries: Adafruit Motor Shield library (v1, AFMotor), Adafruit GFX, Adafruit SSD1306, Servo.
*/

#include <math.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <AFMotor.h>
#include "pins.h"
#include "config.h"

/* ---------- Pumps (on the motor shield ports) ---------- */
AF_DCMotor subPump(SUB_PUMP_PORT);   // M1 submersible (in the growth tank)
AF_DCMotor diaPump(DIA_PUMP_PORT);   // M2 diaphragm (on the growth tank lid)
AF_DCMotor phPump(PH_PUMP_PORT);     // M3 peristaltic (NaHCO3)

/* Which pump fills the growth tank and which returns the water (config.h) */
AF_DCMotor &fillPump   = FILL_WITH_DIAPHRAGM ? diaPump : subPump;
AF_DCMotor &returnPump = FILL_WITH_DIAPHRAGM ? subPump : diaPump;

/* Turn a pump on at full power / off.
   If a pump pushes water the wrong way, swap its two wires on the shield. */
void pumpOn(AF_DCMotor &pump)
{
  pump.setSpeed(255);
  pump.run(FORWARD);
}

void pumpOff(AF_DCMotor &pump)
{
  pump.run(RELEASE);
}

/* ---------- Shared OLED (128x64, I2C 0x3C) ---------- */
Adafruit_SSD1306 display(128, 64, &Wire, -1);

/* ---------- Stage sequencing ---------- */
enum Stage { STAGE_READY, STAGE_NUTRIENTS, STAGE_PH, STAGE_CAPSULE, STAGE_DONE, STAGE_FAULT, STAGE_ESTOP };
Stage stage = STAGE_READY;
const char *faultStage = "";   // name of the stage that failed (shown on the OLED)
bool readyShown = false;       // "Ready" screen drawn once, not every loop
bool endShown = false;         // Done / FAULT / E-STOP screen drawn once, not every loop
                               // (redrawing it every 2 s pushed the real error off the Serial Monitor)

/* ---------- Emergency stop ---------- */
volatile bool estopPressed = false;   // set by the button; stays true until the Arduino is reset

/* ---------- Show one or two lines on the OLED (and Serial) ---------- */
void showMessage(const char line1[], const char line2[])
{
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(line1);
  display.println(line2);
  display.display();

  Serial.print(line1);
  Serial.print(" ");
  Serial.println(line2);
}

/* ---------- Show a label and a number on the OLED (and Serial) ---------- */
void showNumber(const char label[], float value)
{
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(label);
  display.println(value, 1);
  display.display();

  Serial.print(label);
  Serial.print(" ");
  Serial.println(value, 1);
}

/* ---------- TDS probe power (only if TDS_POWER_PIN is wired, see pins.h) ---------- */
void tdsPower(bool on)
{
  if (TDS_POWER_PIN >= 0) {
    digitalWrite(TDS_POWER_PIN, on ? HIGH : LOW);
  }
}

/* ---------- TEST MODE: simulated sensors (SIMULATE_SENSORS in config.h) ----------
   The pumps, drum and mixer still really run. Only the TDS and pH NUMBERS are made up:
   they start at SIM_START_*, each drum pocket raises TDS and lowers pH (Miracle-Gro is acidic),
   each NaHCO3 squirt raises pH, and the resin capsule lowers TDS. Every simulated reading is
   marked [SIM] in the Serial Monitor. Turn it OFF for real runs. */
float simTDS = 0;
float simPH = 0;

float simNoise(float size)                 // small random wobble, like a real probe
{
  return random(-100, 101) / 100.0 * size;
}

void simReset()
{
  randomSeed(analogRead(A0) + micros());
  simTDS = SIM_START_TDS + simNoise(10.0);
  simPH  = SIM_START_PH + simNoise(0.1);   // starts inside the 5.8-6.2 band
  Serial.print("[SIM] start TDS ");
  Serial.print(simTDS, 1);
  Serial.print(" ppm, start pH ");
  Serial.println(simPH, 2);
}

void simNutrientPocket()                   // one drum pocket of Miracle-Gro
{
  if (!SIMULATE_SENSORS) return;
  simTDS += SIM_TDS_PER_POCKET + simNoise(5.0);
  simPH  += SIM_PH_PER_POCKET;
}

void simBakingSoda(float ml)               // one squirt of NaHCO3 solution
{
  if (!SIMULATE_SENSORS) return;
  simPH  += SIM_PH_PER_ML * ml;
  simTDS += SIM_TDS_PER_ML * ml;
}

void simResinSoak(float seconds)           // resin capsule: C = C0 * e^(-k t)
{
  if (!SIMULATE_SENSORS) return;
  simTDS = simTDS * exp(-SIM_RESIN_K * seconds);
}

float readTDS()
{
  if (SIMULATE_SENSORS) {
    waitMs(500);                // same pause as a real reading
    float t = simTDS + simNoise(2.0);
    Serial.print("[SIM] ");
    return t;
  }

  if (TDS_POWER_PIN >= 0) {
    tdsPower(true);
    waitMs(500);                // let the TDS board start up
  }

  long total = 0;
  for (int i = 0; i < NUM_READINGS; i++) {   // average the readings
    total = total + analogRead(TDS_PIN);
    waitMs(50);
  }
  tdsPower(false);              // off again so it can't disturb the pH probe

  float average = (float)total / NUM_READINGS;
  float voltage = average * VREF / 1023.0;

  /* temperature compensation (2% per degree from 25 C) */
  float coefficient = 1.0 + 0.02 * (WATER_TEMP - 25.0);
  float v = voltage / coefficient;

  /* convert voltage to ppm (DFRobot TDS formula) */
  float tds = (133.42 * pow(v, 3) - 255.86 * pow(v, 2) + 857.39 * v) * 0.5;

  return tds; // in ppm
}

/* ---------- Turn everything off (used on a fault and when finished) ---------- */
void allOff()
{
  pumpOff(phPump);
  pumpOff(subPump);
  pumpOff(diaPump);
  dispenserStop();   // ntr_disp.ino
  mixerStop();   // gearbox.ino
}

/* ---------- Stop everything and remember which stage failed ---------- */
void enterFault(const char *where)
{
  allOff();
  faultStage = where;
  stage = STAGE_FAULT;
  endShown = false;
  Serial.print("FAULT in stage: ");
  Serial.println(where);
}

/* ---------- Emergency stop button ---------- */

/* Runs the instant the button is pressed (interrupt on ESTOP_PIN).
   It only sets the flag. The pumps, mixer and dispenser are on the motor shield / servo
   library, which is not safe to use inside an interrupt, so waitMs() switches them all
   off within a few milliseconds instead. */
void estopISR()
{
  estopPressed = true;
}

/* True once the button has been pressed. Also reads the pin directly,
   so the button still works if it is wired to a pin without an interrupt. */
bool estopActive()
{
  if (digitalRead(ESTOP_PIN) == LOW) {
    estopPressed = true;
  }
  return estopPressed;
}

/* Use this instead of delay(). Waits ms milliseconds and returns true,
   or turns everything off and returns false as soon as the button is pressed. */
bool waitMs(unsigned long ms)
{
  unsigned long start = millis();

  while (millis() - start < ms) {
    if (estopActive()) {
      allOff();
      return false;
    }
  }
  return !estopActive();
}

/* ---------- Start button ---------- */
bool startPressed()
{
  if (digitalRead(START_PIN) == LOW) {
    delay(30);                                  // debounce
    return digitalRead(START_PIN) == LOW;
  }
  return false;
}

void setup()
{
  Serial.begin(9600);

  pinMode(ESTOP_PIN, INPUT_PULLUP); // emergency stop initialized before everything
  if (digitalPinToInterrupt(ESTOP_PIN) != NOT_AN_INTERRUPT) {
    attachInterrupt(digitalPinToInterrupt(ESTOP_PIN), estopISR, FALLING);
  }
  pinMode(START_PIN, INPUT_PULLUP);
  if (TDS_POWER_PIN >= 0) {
    pinMode(TDS_POWER_PIN, OUTPUT);
    tdsPower(false);
  }

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED not found");
  }

  /* each init sets its own pins to a safe (off) state */
  nutrientsInit();
  phInit();
  capsuleInit();
  bool gearboxOk = gearboxInit();

  allOff();
  showMessage("System", "Starting");
  waitMs(2000);

  if (SIMULATE_SENSORS) {
    showMessage("TEST MODE", "fake TDS/pH");
    Serial.println("*** TEST MODE: TDS and pH readings are SIMULATED (SIMULATE_SENSORS = true) ***");
    simReset();
    waitMs(3000);
  }

  /* gearbox model says the motor cannot drive the mixer: do not start the cycle */
  if (!gearboxOk) {
    enterFault("Gearbox");
    return;
  }

  if (WAIT_FOR_START) {
    stage = STAGE_READY;
    printTestMenu();                 // test_menu.ino
  } else {
    stage = STAGE_NUTRIENTS;
  }
}

void loop()
{
  /* emergency stop overrides every stage */
  if (estopActive() && stage != STAGE_ESTOP) {
    allOff();
    stage = STAGE_ESTOP;
    endShown = false;
    Serial.println("EMERGENCY STOP pressed - cycle terminated. Reset the Arduino to start again.");
  }

  bool ok;

  switch (stage) {

    case STAGE_READY:
      if (!readyShown) {
        showMessage("Ready", "Press START");
        readyShown = true;
      }
      /* the test menu runs one command per key; g (or the START button) starts the cycle */
      if (startPressed() || testMenuPoll()) {
        Serial.println("Starting the cycle");
        if (SIMULATE_SENSORS) simReset();     // test mode: fresh made-up starting values
        stage = STAGE_NUTRIENTS;
      }
      break;

    case STAGE_NUTRIENTS:
      showMessage("Stage 1", "Nutrients");
      ok = runNutrientStage();
      if (estopPressed) break;   // stopped by the button: handled at the top of loop()
      if (ok) {
        Serial.println("Nutrients done -> pH stage");
        stage = STAGE_PH;
      } else {
        enterFault("Nutrients");
      }
      break;

    case STAGE_PH:
      showMessage("Stage 2", "pH");
      ok = runPhStage();
      if (estopPressed) break;
      if (ok) {
        Serial.println("pH done -> capsule stage");
        stage = STAGE_CAPSULE;
      } else {
        enterFault("pH");
      }
      break;

    case STAGE_CAPSULE:
      showMessage("Stage 3", "Capsule");
      ok = runCapsuleStage();
      if (estopPressed) break;
      if (ok) {
        Serial.println("Capsule done -> cycle complete");
        stage = STAGE_DONE;
        endShown = false;
      } else {
        enterFault("Capsule");
      }
      break;

    case STAGE_DONE:
      allOff();
      if (!endShown) {
        showMessage("Cycle", "complete");
        endShown = true;
      }
      break;

    case STAGE_FAULT:
      allOff();
      if (!endShown) {
        showMessage("FAULT", faultStage);
        Serial.println("The line(s) above FAULT say why. Reset the Arduino to start again.");
        endShown = true;
      }
      break;

    case STAGE_ESTOP:
      allOff();
      if (!endShown) {
        showMessage("E-STOP", "Press RST");
        endShown = true;
      }
      break;
  }
}
