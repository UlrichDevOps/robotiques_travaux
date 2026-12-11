
#include <MeAuriga.h>
#include <ArduinoJson.h>
#include <Adafruit_seesaw.h>

const bool REGARDE_DROITE_PREMIER = true;

const bool AVANCEMENT_DEVANT = true;

const int LED_AVANT_PREMIERE = 1;

const int ANGLE_GAUCHE = -90;
const int ANGLE_DROITE = 90;

#define BAUDS 115200

#define NB_IR 5
#define TOLERANCE 2

#define BUZZER_PIN  45

#define LEDNUM 12
#define LEDPIN 44

#define ENC_PULSE  9
#define ENC_RATIO 39.267
#define CIRC_WHEEL 20.42

const float DIST_BOITE_VUE = 50;   
const float DIST_COLIS = 20;   
const float DIST_COTE_BLOQUE = 30; 
const float DIST_ARRIVEE_MANUELLE = 10;   
const float DIST_STATIONNEMENT = 8;   

const float AVANCE_AXE_CM = 8;
const float AVANCE_STATIONNEMENT = 12;

const int JONCTION_MIN_CAPTEURS = 4;

const unsigned long DELAI_LIGNE_PERDUE = 300; 
const unsigned long DELAI_STABILISATION = 400;   
const unsigned long DELAI_MAX_DEPLACEMENT = 3000;  
const unsigned long DELAI_MAX_PIVOT = 5000; 
const unsigned long DELAI_MAX_CALIBRATION = 20000; 
const unsigned long DUREE_LED_CHECKPOINT_A = 3000; 
const unsigned long DUREE_ARC_EN_CIEL_FIN = 5000;

enum Mode {
  AUTO,
  MAN
};
Mode currentMode = AUTO;

enum Checkpoint {
  UNDEFINED,
  A, B, C,
  D, E, F
};
Checkpoint currentCheckpoint = UNDEFINED;

enum Action {
  AVANCER,
  TOURNER_GAUCHE,
  RECULER,
  TOURNER_DROITE,
  ARRET,
  KLAXONNER
};
Action currentAction = ARRET;

enum State {
  ATTENTE,
  CALIBRATION,
  DEMARRAGE,
  RECHERCHE_LIGNE,
  SUIVI_LIGNE,
  VIRAGE,
  APPROCHE_COLIS,
  DEMI_TOUR,
  ATTENTIF,
  VERIFICATION,
  STATIONNEMENT,
  MANUEL,
  TERMINE
};
State currentState = ATTENTE;

enum Search {
  ATTEINDRE_LIGNE,
  PREPARER_ROTATION
};
Search currentSearchState = ATTEINDRE_LIGNE;

struct Capteur
{
  int valeurMin = 1023;
  int valeurMax = 0;
  int valeurLue = 0;
  int valeurNormalisee = 0;
  int seuil = 500;
  bool sur_ligne = false;
};

Adafruit_seesaw ss;
MeGyro gyro(0, 0x69);
MeRGBLed led(PORT0, LEDNUM);
MeEncoderOnBoard encoder_1(SLOT1);
MeEncoderOnBoard encoder_2(SLOT2);
MeUltrasonicSensor ultrasonicSensor(PORT_10);

Capteur capteurs[NB_IR];

unsigned long currentTime = 0;
unsigned long startTime = 0;
unsigned long elapsedTime = 0;

String command = "";
bool cmdReceived = false;

bool is_calibrated = false;
bool debugMode = true;

bool actionStarted = false;
bool manualModeFlag = false;
bool automaticModeFlag = false;

bool chronoStarted = false;
bool chronoStopped = false;

bool parcelCollected = false;
bool parcelDropped = false;
int  tCount = 0;                 
bool manualMoved = false;        

bool overlayActive = false;   
unsigned long overlayUntil = 0;

int semiCircleAngle = 180;
int circleAngle = 360;
int turnAngle = ANGLE_GAUCHE;
State nextStateAfterTurn = SUIVI_LIGNE;

int speed = 100;
int pivotingSpeed = 55;
int attentiveSpeed = 50;
int approachSpeed = 60;
float distance = 400;

uint8_t stateGeneration = 0;
bool stateEntryForced = false;

float integral = 0;
float lastError = 0;

void stopEngine()
{
  encoder_1.setTarPWM(0);
  encoder_2.setTarPWM(0);
}

void forward(int speed, bool firstRun) {
  static double zAngleGoal = 0.0;

  static double error = 0.0;
  static double previousError = 0.0;
  static double output = 0;

  double kd = 5.2;
  double kp = 3.1;

  if (firstRun) {
    gyro.resetData();
    zAngleGoal = gyro.getAngleZ();
    previousError = 0.0;
    firstRun = 0;

    encoder_1.setTarPWM(-speed);
    encoder_2.setTarPWM(speed);
  }

  error = gyro.getAngleZ() - zAngleGoal;
  output = kp * error + kd * (error - previousError);
  previousError = error;

  encoder_1.setTarPWM(-speed - output);
  encoder_2.setTarPWM(speed - output);
}

void backward(int speed, bool firstRun) {
  static double zAngleGoal = 0.0;
  static double error = 0.0;
  static double previousError = 0.0;
  static double output = 0;

  double kd = 3.0;
  double kp = 1.0;

  if (firstRun) {
    gyro.resetData();
    zAngleGoal = gyro.getAngleZ();
    previousError = 0.0;
    firstRun = 0;

    encoder_1.setTarPWM(speed);
    encoder_2.setTarPWM(-speed);
  }

  error = gyro.getAngleZ() - zAngleGoal;
  output = kp * error + kd * (error - previousError);
  previousError = error;

  encoder_1.setTarPWM(speed - output);
  encoder_2.setTarPWM(-speed - output);
}

void turnLeft(int speed) {
  encoder_1.setTarPWM(-speed);
  encoder_2.setTarPWM(-speed);
}

void turnRight(int speed) {
  encoder_1.setTarPWM(speed);
  encoder_2.setTarPWM(speed);
}

void isr_process_encoder_1(void)
{
  if (digitalRead(encoder_1.getPortB()) == 0)
  {
    encoder_1.pulsePosMinus();
  }
  else
  {
    encoder_1.pulsePosPlus();
  }
}

void isr_process_encoder_2(void)
{
  if (digitalRead(encoder_2.getPortB()) == 0)
  {
    encoder_2.pulsePosMinus();
  }
  else
  {
    encoder_2.pulsePosPlus();
  }
}

void configureEncoders(void)
{
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);

  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);

  encoder_1.setPulse(ENC_PULSE);
  encoder_2.setPulse(ENC_PULSE);

  encoder_1.setRatio(ENC_RATIO);
  encoder_2.setRatio(ENC_RATIO);

  encoder_1.setPosPid(1.8, 0, 1.2);
  encoder_2.setPosPid(1.8, 0, 1.2);

  encoder_1.setSpeedPid(0.18, 0, 0);
  encoder_2.setSpeedPid(0.18, 0, 0);
}

void encodersTask(void)
{
  encoder_1.loop();
  encoder_2.loop();
}

void advanceBy(float d)
{
  long degree = (long)((d * 360.0) / CIRC_WHEEL);

  encoder_1.move(-degree);
  encoder_2.move(degree);
}

bool advanceDone()
{
  return encoder_1.isTarPosReached() && encoder_2.isTarPosReached();
}


void goStraight(int speed, bool firstRun)
{
  static double zAngleGoal = 0.0;

  static double error = 0.0;
  static double sumError = 0.0;
  static double previousError = 0.0;

  static double correction = 0.0;

  const double kp = 8.5;
  const double ki = 0.2;
  const double kd = 5.5;

  if (firstRun)
  {
    zAngleGoal = gyro.getAngleZ();
    sumError = 0.0;
    previousError = 0.0;

    encoder_1.setMotorPwm(-speed);
    encoder_2.setMotorPwm(speed);

    return;
  }

  error = gyro.getAngleZ() - zAngleGoal;
  sumError += error;

  correction = kp * error + ki * sumError + kd * (error - previousError);
  previousError = error;

  encoder_1.setMotorPwm(-speed - correction);
  encoder_2.setMotorPwm(speed - correction);
}

bool spin(int motorSpeed, int targetAngle, bool firstRun)
{
  static double previousAngle = 0.0;
  static double totalAngle = 0.0;

  if (firstRun)
  {
    totalAngle = 0.0;
    previousAngle = gyro.getAngleZ();
    stopEngine();
    return false;
  }

  double currentAngle = gyro.getAngleZ();
  double difference = currentAngle - previousAngle;

  if (difference > 180) difference -= 360;
  else if (difference < -180) difference += 360;

  totalAngle += difference;
  previousAngle = currentAngle;

  double remaining = (double)targetAngle - totalAngle;
  bool reached = (targetAngle >= 0) ? (remaining <= 0) : (remaining >= 0);

  if (reached)
  {
    stopEngine();
    return true;
  }

  double absRemaining = fabs(remaining);
  int currentSpeed = motorSpeed;

  if (absRemaining <= 20) currentSpeed = min(currentSpeed, 45);
  if (absRemaining <= 10) currentSpeed = min(currentSpeed, 32);
  if (absRemaining <= 5)  currentSpeed = min(currentSpeed, 24);

  int direction = (targetAngle > 0) ? 1 : -1;
  encoder_1.setMotorPwm(direction * currentSpeed);
  encoder_2.setMotorPwm(direction * currentSpeed);

  return false;
}

void gyroTask()
{
  gyro.update();
}

void lectureCapteurs()
{
  for (int i = 0; i < NB_IR; i++)
  {
    capteurs[i].valeurLue = ss.analogRead(i);
  }
}

int capteurLectureNormalisee(int index)
{
  int valeurLue = capteurs[index].valeurLue;
  int valeurMin = capteurs[index].valeurMin;
  int valeurMax = capteurs[index].valeurMax;

  if (!is_calibrated)
  {
    return constrain((long)valeurLue * 1000 / 1023, 0, 1000);
  }

  if (valeurMax <= valeurMin) return 0;

  long n = ((long)(valeurLue - valeurMin) * 1000) / (valeurMax - valeurMin);

  return constrain(n, 0, 1000);
}

void normaliserValeurs()
{
  for (int i = 0; i < NB_IR; i++)
  {
    capteurs[i].valeurNormalisee = capteurLectureNormalisee(i);
  }
}

void mettreAJourSurLigne()
{
  for (int i = 0; i < NB_IR; i++)
  {
    capteurs[i].sur_ligne =
      capteurs[i].valeurNormalisee < capteurs[i].seuil;
  }
}

void sensorsTask()
{
  lectureCapteurs();
  normaliserValeurs();
  mettreAJourSurLigne();
}

bool lineFound()
{
  for (int i = 0; i < NB_IR; i++)
  {
    if (capteurs[i].sur_ligne)
    {
      return true;
    }
  }

  return false;
}

bool lostLine()
{
  return !lineFound();
}

bool junctionDetected()
{
  int count = 0;

  for (int i = 0; i < NB_IR; i++)
  {
    if (capteurs[i].sur_ligne)
    {
      count++;
    }
  }

  return count >= JONCTION_MIN_CAPTEURS;
}

void resetCalibration()
{
  is_calibrated = false;

  for (int i = 0; i < NB_IR; i++)
  {
    capteurs[i].valeurMin = 1023;
    capteurs[i].valeurMax = 0;
  }
}

void updateCalibrationRange()
{
  for (int i = 0; i < NB_IR; i++)
  {
    int val = capteurs[i].valeurLue;

    if (val < capteurs[i].valeurMin)
      capteurs[i].valeurMin = val;

    if (val > capteurs[i].valeurMax)
      capteurs[i].valeurMax = val;
  }
}

double calculerPositionLigne()
{
  double numerateur = 0.0;
  double denominateur = 0.0;

  for (int i = 0; i < NB_IR; i++)
  {
    numerateur += capteurs[i].valeurNormalisee * (i - 2);
    denominateur += capteurs[i].valeurNormalisee;
  }

  if (denominateur == 0) return 0.0;

  double position = (numerateur / denominateur) * 1000.0;

  return position;
}

void resetLinePID()
{
  integral = 0;
  lastError = 0;
}

float computePID(float position, float consigne)
{
  const float kp = 0.08;
  const float ki = 0.0;
  const float kd = 0.02;

  float error = position - consigne;

  integral += error;
  float derivative = error - lastError;
  lastError = error;

  return kp * error + ki * integral + kd * derivative;
}

void suivreLigne(float correction, int baseSpeed) {
  encoder_1.setMotorPwm(-baseSpeed - correction);
  encoder_2.setMotorPwm(baseSpeed - correction);
}

void lineFollowingTask(int baseSpeed)
{
  double position = calculerPositionLigne();
  float correction = computePID(position, 0.0f);

  suivreLigne(correction, baseSpeed);
}

float readDistance(unsigned long t)
{
  static unsigned long previousRead = 0;
  const unsigned long rate = 100;
  static float lastResult = 400;

  if (t - previousRead >= rate)
  {
    previousRead = t;

    float d = ultrasonicSensor.distanceCm();

    if (d >= 0 && d <= 400)
    {
      lastResult = d;
    }
  }

  return lastResult;
}

void startChrono()
{
  if (!chronoStarted)
  {
    startTime = millis();
    chronoStarted = true;
  }
}

void updateChrono()
{
  if (chronoStarted && !chronoStopped)
  {
    elapsedTime = millis() - startTime;
  }
}

void stopChrono()
{
  if (chronoStarted && !chronoStopped)
  {
    elapsedTime = millis() - startTime;
    chronoStopped = true;
  }
}

void ledLoopTask()
{
  static float j;
  static float f;
  static float k;

  for (uint8_t t = 0; t < LEDNUM; t++ )
  {
    uint8_t red = 8 * (1 + sin(t / 2.0 + j / 4.0) );
    uint8_t green = 8 * (1 + sin(t / 1.0 + f / 9.0 + 2.1) );
    uint8_t blue = 8 * (1 + sin(t / 3.0 + k / 14.0 + 4.2) );
    led.setColorAt( t, red, green, blue );
  }
  led.show();

  j += random(1, 6) / 6.0;
  f += random(1, 6) / 6.0;
  k += random(1, 6) / 6.0;
}

void setRingColor(uint8_t red, uint8_t green, uint8_t blue)
{
  for (uint8_t t = 0; t < LEDNUM; t++)
  {
    led.setColorAt(t, red, green, blue);
  }

  led.show();
}

void offRingLEDs()
{
  setRingColor(0, 0, 0);
}

// k-ième LED (1 à 12) du secteur devant (front = true) ou derrière
int sectorLed(bool front, int k)
{
  int first = front ? LED_AVANT_PREMIERE : ((LED_AVANT_PREMIERE - 1 + (LEDNUM / 2)) % LEDNUM) + 1;

  return ((first - 1 + k) % LEDNUM) + 1;
}

void refreshLeds()
{
  for (int i = 0; i < LEDNUM / 2; i++)
  {
    int p = sectorLed(AVANCEMENT_DEVANT, i);
    int c = sectorLed(!AVANCEMENT_DEVANT, i);

    if (i < (int)currentCheckpoint)
      led.setColor(p, 50, 0, 50);
    else
      led.setColor(p, 0, 0, 0);

    if (parcelDropped)
      led.setColor(c, 0, 255, 0);
    else if (parcelCollected)
      led.setColor(c, 255, 100, 0);
    else
      led.setColor(c, 0, 0, 0);
  }

  if (overlayActive)
  {
    led.setColor(2, 255, 0, 0);
    led.setColor(9, 255, 0, 0);
  }

  led.show();
}

void ledOverlayTask(unsigned long t)
{
  if (overlayActive && t >= overlayUntil)
  {
    overlayActive = false;
    refreshLeds();
  }
}

void sendTelemetry(bool periodic, int etat, int cp)
{
  StaticJsonDocument<256> doc;

  doc["ts"] = millis();
  doc["chrono"] = elapsedTime;

  if (periodic)
  {
    doc["gz"] = gyro.getAngleZ();

    JsonObject pwm = doc.createNestedObject("pwm");
    pwm["l"] = -encoder_1.getCurPwm();
    pwm["r"] = encoder_2.getCurPwm();

    JsonArray capt = doc.createNestedArray("capt");
    for (int i = 0; i < NB_IR; i++)
    {
      capt.add(capteurs[i].valeurNormalisee);
    }
  }

  if (etat >= 0) doc["etat"] = etat;
  if (cp > 0)    doc["cp"] = cp;

  serializeJson(doc, Serial);
  Serial.println();
}

void telemetryTask(unsigned long ct)
{
  static unsigned long lastTime = 0;
  static int lastEtat = -1;
  const unsigned long rate = 1000;

 
  if ((int)currentState != lastEtat || stateEntryForced)
  {
    lastEtat = (int)currentState;
    stateEntryForced = false;
    sendTelemetry(false, lastEtat, -1);
  }

  if (ct - lastTime < rate) return;
  lastTime = ct;

  sendTelemetry(true, -1, -1);
}

void completeCheckpoint(Checkpoint cp)
{
  if ((int)cp <= (int)currentCheckpoint) return;

  currentCheckpoint = cp;

  if (cp == A)
  {
    overlayActive = true;
    overlayUntil = millis() + DUREE_LED_CHECKPOINT_A;
  }

  refreshLeds();
  sendTelemetry(false, -1, (int)cp);
}

void resetMission()
{
  chronoStarted = false;
  chronoStopped = false;
  startTime = 0;
  elapsedTime = 0;

  currentCheckpoint = UNDEFINED;
  parcelCollected = false;
  parcelDropped = false;
  tCount = 0;
  manualMoved = false;
  overlayActive = false;

  currentSearchState = ATTEINDRE_LIGNE;
  turnAngle = ANGLE_GAUCHE;
  nextStateAfterTurn = SUIVI_LIGNE;

  resetLinePID();
  stateGeneration++;
  refreshLeds();
}

// Vrai si l'état doit (re)faire son entrée, y compris après une commande
// externe (GO, C, STOP, MAN) qui l'a interrompu en cours de route.
bool stateNeedsEntry(bool &firstTime, uint8_t &seenGeneration)
{
  if (seenGeneration != stateGeneration)
  {
    seenGeneration = stateGeneration;
    firstTime = true;
  }

  return firstTime;
}

void changeStateFromCommand(State s)
{
  stopEngine();
  analogWrite(BUZZER_PIN, 0);

  stateGeneration++;
  stateEntryForced = true;
  currentState = s;
}

void enterManualMode()
{
  manualModeFlag = true;
  automaticModeFlag = false;

  currentMode = MAN;
  currentAction = ARRET;

  changeStateFromCommand(MANUEL);
}

void waitingState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;

  if (stateNeedsEntry(firstTime, gen))
  {
    stopEngine();
    firstTime = false;
    return;
  }
}

void calibrationState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;
  static unsigned long deadline = 0;

  if (stateNeedsEntry(firstTime, gen))
  {
    resetCalibration();
    spin(pivotingSpeed, 0, true);
    deadline = t + DELAI_MAX_CALIBRATION;
    firstTime = false;
    return;
  }

  updateCalibrationRange();

  bool transition = spin(pivotingSpeed, circleAngle, false) || t >= deadline;

  if (transition)
  {
    stopEngine();
    is_calibrated = true;

    firstTime = true;
    currentState = ATTENTE;
  }
}

void startupState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;
  static unsigned long phaseStart = 0;
  static unsigned long lastAnim = 0;
  static uint8_t step = 0;

  if (stateNeedsEntry(firstTime, gen))
  {
    phaseStart = t;
    lastAnim = 0;
    step = 0;
    offRingLEDs();
    firstTime = false;
    return;
  }

  unsigned long el = t - phaseStart;

  if (el < 3000)
  {
    if (t - lastAnim >= 30)
    {
      lastAnim = t;
      ledLoopTask();
    }
  }
  else if (el < 4000)
  {
    if (step < 1)
    {
      step = 1;
      setRingColor(255, 0, 0);
      Serial.println("3");
    }
  }
  else if (el < 5000)
  {
    if (step < 2)
    {
      step = 2;
      setRingColor(255, 255, 0);
      Serial.println("2");
    }
  }
  else if (el < 6000)
  {
    if (step < 3)
    {
      step = 3;
      setRingColor(0, 255, 0);
      Serial.println("1");
    }
  }

  bool transition = el >= 6000;

  if (transition)
  {
    refreshLeds();            
    startChrono();           
    Serial.println("GO! Boy");

    firstTime = true;
    currentSearchState = ATTEINDRE_LIGNE;
    currentState = RECHERCHE_LIGNE;
  }
}

void searchState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;
  static unsigned long deadline = 0;

  if (stateNeedsEntry(firstTime, gen))
  {
    currentSearchState = ATTEINDRE_LIGNE;
    goStraight(speed, true);
    firstTime = false;
    return;
  }

  switch (currentSearchState)
  {
    case ATTEINDRE_LIGNE:
      goStraight(speed, false);

      if (lineFound())
      {
        advanceBy(AVANCE_AXE_CM);
        deadline = t + DELAI_MAX_DEPLACEMENT;
        currentSearchState = PREPARER_ROTATION;
      }
      break;

    case PREPARER_ROTATION:
      if (advanceDone() || t >= deadline)
      {
        stopEngine();

        turnAngle = ANGLE_GAUCHE;
        nextStateAfterTurn = SUIVI_LIGNE;

        firstTime = true;
        currentSearchState = ATTEINDRE_LIGNE;
        currentState = VIRAGE;
      }
      break;
  }
}

int getAdaptiveLineSpeed()
{
  if (distance <= DIST_BOITE_VUE && distance > DIST_COLIS)
  {
    return min(speed, attentiveSpeed);
  }

  return speed;
}

void lineFollowingState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;

  if (stateNeedsEntry(firstTime, gen))
  {
    resetLinePID();
    firstTime = false;
    return;
  }

  lineFollowingTask(getAdaptiveLineSpeed());

  bool transition = distance <= DIST_BOITE_VUE;

  if (transition)
  {
    firstTime = true;
    currentState = ATTENTIF;
  }
}

void turningState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;
  static unsigned long deadline = 0;

  if (stateNeedsEntry(firstTime, gen))
  {
    spin(pivotingSpeed, 0, true);
    deadline = t + DELAI_MAX_PIVOT;
    firstTime = false;
    return;
  }

  bool transition = spin(pivotingSpeed, turnAngle, false) || t >= deadline;

  if (transition)
  {
    stopEngine();

    firstTime = true;
    currentState = nextStateAfterTurn;
  }
}


void attentiveState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;
  static bool lineLost = false;
  static unsigned long lostSince = 0;

  if (stateNeedsEntry(firstTime, gen))
  {
    lineLost = false;

    if (!parcelCollected)
    {
      completeCheckpoint(A);
    }

    firstTime = false;
    return;
  }

  lineFollowingTask(getAdaptiveLineSpeed());

  if (!parcelCollected)
  {
    bool lost = lostLine();

    if (lost && !lineLost)
    {
      lineLost = true;
      lostSince = t;
    }
    else if (!lost)
    {
      lineLost = false;
    }

    bool transition = distance <= DIST_COLIS
                   || (lineLost && (t - lostSince >= DELAI_LIGNE_PERDUE));

    if (transition)
    {
      stopEngine();

      firstTime = true;
      currentState = APPROCHE_COLIS;
    }

    return;
  }

  bool transition = junctionDetected();

  if (transition)
  {
    stopEngine();

    Checkpoint cp = (Checkpoint)min((int)C + tCount, (int)D);
    tCount++;
    completeCheckpoint(cp);

    firstTime = true;
    currentState = VERIFICATION;
  }
}

void approachParcelState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;
  static unsigned long deadline = 0;

  if (stateNeedsEntry(firstTime, gen))
  {
    goStraight(approachSpeed, true);
    deadline = t + 8000;
    firstTime = false;
    return;
  }

  goStraight(approachSpeed, false);

  bool transition = distance <= DIST_COLIS || t >= deadline;

  if (transition)
  {
    stopEngine();

    parcelCollected = true;    
    refreshLeds();
    completeCheckpoint(B);

    firstTime = true;
    currentState = DEMI_TOUR;
  }
}

void uTurnState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;
  static uint8_t step = 0;
  static unsigned long deadline = 0;

  if (stateNeedsEntry(firstTime, gen))
  {
    step = 0;
    spin(pivotingSpeed, 0, true);
    deadline = t + DELAI_MAX_PIVOT;
    firstTime = false;
    return;
  }

  if (step == 0)
  {
    if (spin(pivotingSpeed, semiCircleAngle, false) || t >= deadline)
    {
      stopEngine();
      goStraight(speed, true);
      step = 1;
    }
  }
  else
  {
    goStraight(speed, false);

    bool transition = lineFound();

    if (transition)
    {
      firstTime = true;
      currentState = SUIVI_LIGNE;
    }
  }
}


void verificationState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;
  static uint8_t step = 0;
  static unsigned long deadline = 0;

  const int lookAngle = REGARDE_DROITE_PREMIER ? ANGLE_DROITE : ANGLE_GAUCHE;

  if (stateNeedsEntry(firstTime, gen))
  {
    advanceBy(AVANCE_AXE_CM);
    deadline = t + DELAI_MAX_DEPLACEMENT;
    step = 0;
    firstTime = false;
    return;
  }

  switch (step)
  {
    case 0:  
      if (advanceDone() || t >= deadline)
      {
        stopEngine();
        spin(pivotingSpeed, 0, true);
        deadline = t + DELAI_MAX_PIVOT;
        step = 1;
      }
      break;

    case 1:  
      if (spin(pivotingSpeed, lookAngle, false) || t >= deadline)
      {
        stopEngine();
        deadline = t + DELAI_STABILISATION;
        step = 2;
      }
      break;

    case 2:   
      if (t >= deadline)
      {
        if (distance > DIST_COTE_BLOQUE)
        {
          firstTime = true;
          currentState = SUIVI_LIGNE;
        }
        else
        {
          spin(pivotingSpeed, 0, true);
          deadline = t + DELAI_MAX_PIVOT;
          step = 3;
        }
      }
      break;

    case 3:   
      if (spin(pivotingSpeed, -2 * lookAngle, false) || t >= deadline)
      {
        stopEngine();
        deadline = t + DELAI_STABILISATION;
        step = 4;
      }
      break;

    case 4:  
      if (t >= deadline)
      {
        if (distance > DIST_COTE_BLOQUE)
        {
          firstTime = true;
          currentState = SUIVI_LIGNE;
        }
        else
        {
          spin(pivotingSpeed, 0, true);
          deadline = t + DELAI_MAX_PIVOT;
          step = 5;
        }
      }
      break;

    case 5:   
      if (spin(pivotingSpeed, lookAngle, false) || t >= deadline)
      {
        stopEngine();

        firstTime = true;
        currentState = STATIONNEMENT;
      }
      break;
  }
}

void parkingState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;
  static unsigned long deadline = 0;
  static unsigned long armedAt = 0;

  if (stateNeedsEntry(firstTime, gen))
  {
    advanceBy(AVANCE_STATIONNEMENT);
    deadline = t + DELAI_MAX_DEPLACEMENT;
    armedAt = t + DELAI_STABILISATION;    
    firstTime = false;
    return;
  }

  bool transition = advanceDone()
                 || t >= deadline
                 || (t >= armedAt && distance <= DIST_STATIONNEMENT);

  if (transition)
  {
    stopEngine();

    parcelDropped = true;        
    refreshLeds();
    completeCheckpoint(E);

    firstTime = true;
    enterManualMode();
  }
}

void manuelDrivingState(unsigned long t)
{
}

void terminatedState(unsigned long t)
{
  static bool firstTime = true;
  static uint8_t gen = 0;
  static unsigned long animStart = 0;
  static unsigned long lastAnim = 0;
  static bool animDone = false;

  if (stateNeedsEntry(firstTime, gen))
  {
  
    stopEngine();
    animStart = t;
    lastAnim = 0;
    animDone = false;
    firstTime = false;
    return;
  }

  if (animDone) return;

  if (t - animStart < DUREE_ARC_EN_CIEL_FIN)
  {
    if (t - lastAnim >= 30)
    {
      lastAnim = t;
      ledLoopTask();
    }
  }
  else
  {
    animDone = true;
    refreshLeds();
  }
}

void stateManager(unsigned long ct)
{
  switch (currentState)
  {
    case ATTENTE:         waitingState(ct); break;
    case CALIBRATION:     calibrationState(ct); break;
    case DEMARRAGE:       startupState(ct); break;
    case RECHERCHE_LIGNE: searchState(ct); break;
    case SUIVI_LIGNE:     lineFollowingState(ct); break;
    case VIRAGE:          turningState(ct); break;
    case APPROCHE_COLIS:  approachParcelState(ct); break;
    case DEMI_TOUR:       uTurnState(ct); break;
    case ATTENTIF:        attentiveState(ct); break;
    case VERIFICATION:    verificationState(ct); break;
    case STATIONNEMENT:   parkingState(ct); break;
    case MANUEL:          manuelDrivingState(ct); break;
    case TERMINE:         terminatedState(ct); break;
  }
}

void handsOnActions(unsigned long ct)
{
  if (currentAction != ARRET && currentAction != KLAXONNER)
  {
    manualMoved = true;
  }

  switch (currentAction) {
    case AVANCER:
      if (actionStarted) {
        forward(speed, 1);
        actionStarted = false;
      }
      else {
        forward(speed, 0);
      }
    break;

    case TOURNER_GAUCHE:
      turnLeft(80);
    break;

    case RECULER:
      if (actionStarted) {
        backward(speed, 1);
        actionStarted = false;
      }
      else {
        backward(speed, 0);
      }
    break;

    case TOURNER_DROITE:
      turnRight(80);
    break;

    case KLAXONNER:
      analogWrite(BUZZER_PIN, 127);
    break;

    case ARRET:
      stopEngine();
      analogWrite(BUZZER_PIN, 0);
    break;
  }
}

void manualCheckpointTask()
{
  if (!chronoStarted || chronoStopped) return;
  if (!manualMoved) return;
  if ((int)currentCheckpoint >= (int)F) return;

  if (distance <= DIST_ARRIVEE_MANUELLE)
  {
    completeCheckpoint(F);
  }
}

void ModeManagement(unsigned long ct)
{
  switch (currentMode) {
    case MAN:
      handsOnActions(ct);
      manualCheckpointTask();
    break;

    case AUTO:
      stateManager(ct);
    break;
  }
}

int countCommas(String& data)
{
  int count = 0;

  for (int i = 0; i < data.length(); i++)
  {
    if (data[i] == ',')
    {
      count++;
    }
  }
  return count;
}

void manageSimpleOrder(const String& cmd)
{
  if (cmd == "STOP")
  {
    stopChrono();

    Serial.println("J'ai exécuté STOP");

    manualModeFlag = false;
    automaticModeFlag = true;

    currentMode = AUTO;
    currentAction = ARRET;
    changeStateFromCommand(TERMINE);
  }
  else if (cmd == "C")
  {
    Serial.println("J'ai exécuté C");

    manualModeFlag = false;
    automaticModeFlag = true;

    currentAction = ARRET;
    currentMode = AUTO;
    changeStateFromCommand(CALIBRATION);
  }
  else if (cmd == "GO")
  {
    Serial.println("J'ai exécuté GO");

    if (!is_calibrated)
    {
      return;
    }

    resetMission();

    manualModeFlag = false;
    automaticModeFlag = true;

    currentAction = ARRET;
    currentMode = AUTO;
    changeStateFromCommand(DEMARRAGE);
  }
  else if (cmd == "MAN")
  {
    Serial.println("J'ai exécuté MAN");

    manualModeFlag = true;
    automaticModeFlag = false;

    currentMode = MAN;
    currentAction = ARRET;
    changeStateFromCommand(MANUEL);
  }
  else if (cmd == "W")
  {
    Serial.println("J'ai exécuté W");

    if (manualModeFlag) {
      actionStarted = true;
      currentAction = AVANCER;
    } else {Serial.println("Vous n'êtes pas en mode manuel!");}
  }
  else if (cmd == "A")
  {
    Serial.println("J'ai exécuté A");

    if (manualModeFlag) {
      currentAction = TOURNER_GAUCHE;
    } else {Serial.println("Vous n'êtes pas en mode manuel!");}
  }
  else if (cmd == "S")
  {
    Serial.println("J'ai exécuté S");

    if (manualModeFlag) {
      actionStarted = true;
      currentAction = RECULER;
    } else {Serial.println("Vous n'êtes pas en mode manuel!");}
  }
  else if (cmd == "D")
  {
    Serial.println("J'ai exécuté D");

    if (manualModeFlag) {
      currentAction = TOURNER_DROITE;
    } else {Serial.println("Vous n'êtes pas en mode manuel!");}
  }
  else if (cmd == "T")
  {
    Serial.println("J'ai exécuté T");

    if (manualModeFlag) {
      currentAction = ARRET;
    } else {Serial.println("Vous n'êtes pas en mode manuel!");}
  }
  else if (cmd == "E")
  {
    Serial.println("J'ai exécuté E");

    if (manualModeFlag) {
      currentAction = KLAXONNER;
    } else {Serial.println("Vous n'êtes pas en mode manuel!");}
  }
}

void parseData(String& receivedData)
{
  bool isFromBLE = false;

  if (receivedData.length() >= 2)
  {
    if ((uint8_t)receivedData[0] == 0xFF && (uint8_t)receivedData[1] == 0x55)
    {
      receivedData.remove(0, 2);
      isFromBLE = true;
    }
    else if (receivedData.startsWith("!!"))
    {
      receivedData.remove(0, 2);
    }

  }

  if (debugMode)
  {
    Serial.print(F("Reçu du "));
    Serial.print(isFromBLE ? F("BLE") : F("Moniteur Série"));
    Serial.print(" : ");
    Serial.println(receivedData);
  }

  int index = receivedData.indexOf(',');
  int nbCommas = countCommas(receivedData);

  if (index == -1)
  {
    manageSimpleOrder(receivedData);
  }
  else if (receivedData.startsWith("p,") && nbCommas == 1)
  {
    // Puissance
    // p,X commence par p, Puissance
    int value = receivedData.substring(index + 1).toInt();

    if (value >= 50 && value <= 255)
    {
      speed = value;
    }
    else
    {Serial.println("Vitesse de croisière entre 50 et 255");}
  }
  else if (receivedData.startsWith("l,"))
  {
    // Lumière

    if (nbCommas == 3)
    {
      //RGB Global
      // l,255,0,0     l, + 3virgules
      String data = receivedData.substring(index + 1);

      int firstComma = data.indexOf(',');
      int secondComma = data.indexOf(',', firstComma + 1);

      uint8_t r = data.substring(0, firstComma).toInt();
      uint8_t g = data.substring(firstComma + 1, secondComma).toInt();
      uint8_t b = data.substring(secondComma + 1).toInt();

      offRingLEDs();
      setRingColor(r, g, b);

    }
    else if (nbCommas == 4)
    {
      //RGB individuel
      // l,i,255,0,0   l, + 4virgules RGB plus precis
      // i de 1 à LEDNUM

      String data = receivedData.substring(index + 1);

      int firstComma = data.indexOf(',');
      int secondComma = data.indexOf(',', firstComma + 1);
      int thirdComma = data.indexOf(',', secondComma + 1);

      uint8_t i = data.substring(0, firstComma).toInt();
      uint8_t r = data.substring(firstComma + 1, secondComma).toInt();
      uint8_t g = data.substring(secondComma + 1, thirdComma).toInt();
      uint8_t b = data.substring(thirdComma + 1).toInt();

      if (i >= 1 && i <= LEDNUM)
      {
        offRingLEDs();
        led.setColor(i, r, g, b); 
        led.show();
      }
    }
  }
}

void consumeOrder()
{
  if (cmdReceived)
  {
    command.trim();
    parseData(command);

    command = "";
    cmdReceived = false;
  }
}

void serialEvent()
{
  if (Serial.available())
  {
    char inChar = (char)Serial.read();
    command += inChar;

    if (inChar == '\n') {cmdReceived = true;}
  }
}


void setup() {
  attachInterrupt(encoder_1.getIntNum(), isr_process_encoder_1, RISING);
  attachInterrupt(encoder_2.getIntNum(), isr_process_encoder_2, RISING);

  configureEncoders();

  ss.begin();
  gyro.begin();
  led.setpin(LEDPIN);
  pinMode(BUZZER_PIN, OUTPUT);

  Serial.begin(BAUDS);

  offRingLEDs();
}

void loop() {
  encodersTask();
  gyroTask();
  currentTime = millis();
  updateChrono();
  distance = readDistance(currentTime);
  sensorsTask();
  consumeOrder();
  ledOverlayTask(currentTime);
  ModeManagement(currentTime);
  telemetryTask(currentTime);
}