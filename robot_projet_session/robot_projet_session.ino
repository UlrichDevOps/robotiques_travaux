#include <MeAuriga.h>
#include <ArduinoJson.h>
#include <Adafruit_seesaw.h>

#define BAUDS 115200

#define NB_IR 5
#define TOLERANCE 2

#define BUZZER_PIN  45

#define LEDNUM 12
#define LEDPIN 44
#define RINGALLLEDS 0

#define ENC_PULSE  9
#define ENC_RATIO 39.267
#define CIRC_WHEEL 20.42

Adafruit_seesaw ss;
MeGyro gyro(0, 0x69);
MeRGBLed led(PORT0, LEDNUM);
MeEncoderOnBoard encoder_1(SLOT1);
MeEncoderOnBoard encoder_2(SLOT2);
MeUltrasonicSensor ultrasonicSensor(PORT_10);

typedef enum Mode {
  AUTO,
  MAN,
}; 
Mode currentMode = AUTO;

typedef enum Checkpoint {
  UNDEFINED,
  A, B, C,
  D, E, F
};
Checkpoint currentCheckpoint = UNDEFINED;

typedef enum Action {
  AVANCER,
  TOURNER_GAUCHE,
  RECULER,
  TOURNER_DROITE,
  ARRET,
  KLAXONNER
}; 
Action currentAction = ARRET;

typedef enum State {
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

typedef enum Search {
  ATTEINDRE_LIGNE,
  PREPARER_ROTATION,
  RETROUVER_LIGNE
};
Search currentSearchState = ATTEINDRE_LIGNE;

struct Capteur
{
  int valeurMin = 1023;
  int valeurMax = 0;
  int valeurLue;
  int valeurNormalisee;
  int seuil = 500;
  bool sur_ligne = false;
};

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

bool  parcelCollected = false;

int semiCircleAngle = 180;
int circleAngle = 360;
int turnAngle = -90;

int speed = 100;
int pivotingSpeed = 80;
int attentiveSpeed = 50;
float distance;

void setup() {
  // put your setup code here, to run once:
  attachInterrupt(encoder_1.getIntNum(), isr_process_encoder_1, RISING);
  attachInterrupt(encoder_2.getIntNum(), isr_process_encoder_2, RISING);

  configureEncoders();

  ss.begin();
  gyro.begin();
  led.setpin(LEDPIN);
  pinMode(BUZZER_PIN, OUTPUT);

  Serial.begin(BAUDS);
}

void goStraight(int speed = 100, bool firstRun = false);
bool spin(int speed, int targetAngle, bool firstRun = false);

void loop() {
  // put your main code here, to run repeatedly:
  encodersTask();
  gyroTask();
  currentTime = millis();
  updateChrono();
  distance = readDistance(currentTime);
  consumeOrder();
  ModeManagement(currentTime);
  telemetryTask(currentTime);
  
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

      offRingLEDs();
      led.setColorAt(i, r, g, b);
      led.show();
    }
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

    stopEngine();
    analogWrite(BUZZER_PIN, 0);

    currentMode = AUTO;
    currentState = ATTENTE;
    currentAction = ARRET;

    manualModeFlag = false;
    automaticModeFlag = true;
  }
  else if (cmd == "C")
  {
    Serial.println("J'ai exécuté C");

    stopEngine();

    manualModeFlag = false;
    automaticModeFlag = true;

    currentAction = ARRET;
    currentMode = AUTO;
    currentState = CALIBRATION;
  }
  else if (cmd == "GO")
  {
    Serial.println("J'ai exécuté GO");

    stopEngine();
    analogWrite(BUZZER_PIN, 0);

    manualModeFlag = false;
    automaticModeFlag = true;

    currentAction = ARRET;
    currentMode = AUTO;
    currentState = DEMARRAGE;
  }
  else if (cmd == "MAN")
  {
    Serial.println("J'ai exécuté MAN");

    stopEngine();
    analogWrite(BUZZER_PIN, 0);

    manualModeFlag = true;
    automaticModeFlag = false;

    currentMode = MAN;
    currentAction = ARRET;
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
      // stopEngine()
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



#pragma region LED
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
  for (uint8_t t = 0; t < LEDNUM; t++)
  {
    led.setColorAt(t, 0, 0, 0);
  }
  led.show();
}

void turnOnPackageLeds()
{
  led.setColorAt(2, 255, 0, 0);
  led.setColorAt(9, 255, 0, 0);
  led.show();
}

void turnOffPackageLeds()
{
  led.setColorAt(2, 0, 0, 0);
  led.setColorAt(9, 0, 0, 0);
  led.show();
}
#pragma endregion

#pragma region GESTION
void ModeManagement(unsigned long ct)
{
  switch (currentMode) {
    case MAN:
      handsOnActions(ct);
    break;

    case AUTO:
      stateManager(ct);
    break;

  }
}

void handsOnActions(unsigned long ct)
{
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
      stopEngine();;
      analogWrite(BUZZER_PIN, 0);

    break;
  }
}

void stateManager(unsigned long ct)
{
  switch (currentState)
  {
    case ATTENTE : waitingState(); break;
    case CALIBRATION: calibrationState(); break;
    case DEMARRAGE: startupState(ct); break;
    case RECHERCHE_LIGNE: searchState(ct); break;
    case SUIVI_LIGNE: lineFollowingState(); break;
    case VIRAGE: turningState(); break;
    case ATTENTIF: attentiveState(ct); break;
    case DEMI_TOUR: UTurnState(); break;
    case MANUEL: manuelDrivingState(); break;
  }
}
#pragma endregion

#pragma region GUIDAGE AUTOMATIQUE
void waitingState()
{
  static bool firstTime = true;

  if (firstTime)
  {
    Serial.println("Attente");
    firstTime = false;
  }
  
}

void startupState(unsigned long ct)
{
  static bool firstTime = true;
  static unsigned long startTime = 0;

  if (firstTime)
  {
    Serial.println("DEMARRAGE");
    startTime = ct;
    firstTime = false;
  }

  unsigned long elapsedTime = ct - startTime;

  // Les sessions d'animation de l'anneau de LED
  if (elapsedTime < 3000)
  {
    ledLoopTask();
  }
  else if (elapsedTime < 4000)
  {
    setRingColor(255, 0, 0);
    Serial.println("3");
  }
  else if (elapsedTime < 5000)
  {
    setRingColor(255, 255, 0);
    Serial.println("2");
  }
  else
  {
    setRingColor(0, 255, 0);
    Serial.println("1");
  }

  bool transition = elapsedTime >= 6000;

  if (transition)
  {
    offRingLEDs();
    firstTime = true;
    currentState = RECHERCHE_LIGNE;
  }
}

void turningState()
{
  static bool firstTime = true;
  static bool firstSpinRun = true;

  if(firstTime)
  {
    Serial.println("VIRAGE");
    firstTime = false;
    return;
  }

  bool transition = spin(pivotingSpeed, -90, firstSpinRun);

  if (transition)
  {
    stopEngine();

    firstTime = true;
    firstSpinRun = true;

    
    currentState = SUIVI_LIGNE;
  }
  else
  {
    firstSpinRun = false;
  }
}

void attentiveState(unsigned long t)
{
  static bool firstTime = true;
  static unsigned long ledStartTime = 0;
  static bool ledsActive = false;

  if (firstTime)
  {
    Serial.println("ATTENTIF");

    if (!parcelCollected)
    {
      currentCheckpoint = A;

      turnOnPackageLeds();
      ledStartTime = t;
      ledsActive = true;
    }

    firstTime = false;
    return;
  }


  lineFollowingTask(attentiveSpeed);

  if (!parcelCollected)
  {
    if (ledsActive && t - ledStartTime >= 3000)
    {
      turnOffPackageLeds();
      ledsActive = false;
    }

    if (distance <= 20)
    {
      stopEngine();

      firstTime = true;
      currentState = APPROCHE_COLIS;
    }

    return;
  }

  if (junctionDetected())
  {
    stopEngine();

    firstTime = true;
    currentState = VIRAGE;

    turnAngle = 90;
  }
}

void searchState(unsigned long t)
{
  switch (currentSearchState)
  {
    case ATTEINDRE_LIGNE:
      atteindreLigneState(t);
      break;

    case PREPARER_ROTATION:
      preparerRotationState(t);
      break;

    case RETROUVER_LIGNE:
      retrouverLigneState();
      break;
  }
}

#pragma region SOUS ETATS SEARCH LIGNE

void atteindreLigneState(unsigned long t)
{
  static bool firstTime = true;

  if (firstTime)
  {
    Serial.println("atteindreLigneState");
    startChrono();
    goStraight(speed, true);
    firstTime = false;
    return;
  }

  lectureCapteurs();
  normaliserValeurs();
  mettreAJourSurLigne();

  goStraight(speed);

  bool transition = lineFound();

  if (transition)
  {
    firstTime = true;
    stopEngine();
    currentSearchState = PREPARER_ROTATION;
  }
}

void preparerRotationState(unsigned long t)
{
  static bool firstTime = true;

  if (firstTime)
  {
    Serial.println("preparerRotationState");
    goTo(8);
    firstTime = false;
    return;
  }

  bool transition = encoder_1.isTarPosReached() && encoder_2.isTarPosReached();

  if (transition)
  {
    firstTime = true;
    currentSearchState = RETROUVER_LIGNE;
    currentState = VIRAGE;
  }
}

void retrouverLigneState()
{
  static bool firstTime = true;

  if (firstTime)
  {
    Serial.println("RETROUVER LIGNE");
    firstTime = false;
    goStraight(speed,true);
    return;
  }

  lectureCapteurs();
  normaliserValeurs();
  mettreAJourSurLigne();

  bool transition = lineFound();
  if (transition)
  {
    stopEngine();
    firstTime = true;

    currentSearchState = ATTEINDRE_LIGNE;
    currentState = SUIVI_LIGNE;
  }
  else
  {
    goStraight(speed);
  }
}

#pragma endregion

void manuelDrivingState()
{}

void calibrationState()
{
  static bool firstTime = true;

  if (firstTime)
  {
    Serial.println("Calibration");
    firstTime = false;
  }

  calibrationAutomatic();

  bool transition = is_calibrated;

  if (transition)
  {
    Serial.println("FIN CALIBRATION !");
    firstTime = true;
    currentState = ATTENTE;
  }

}

void lineFollowingState()
{
  static bool firstObject = true;
  static bool firstTime = true;
  
  if (firstTime)
  {
    Serial.println("SUIVRE_LIGNE");
    firstTime = false;
  }

  lineFollowingTask(speed);

  if (distance <= 50)
  {
    firstTime = true;
    currentState = ATTENTIF;
    return;
  }
  
  

}

void UTurnState()
{
  static bool firstTime = true;
  static bool firstRun = true;

  if (firstTime)
  {
    Serial.println("DEMI TOUR");
    firstTime = false;
  }

  if (spin(pivotingSpeed, semiCircleAngle, firstRun))
  {
    stopEngine();

    firstRun = true;
    firstTime = true;

    currentState = SUIVI_LIGNE;
  }
  else
  {
    firstRun = false;
  }
}
#pragma endregion

#pragma region DEPLACEMENT_MANUELS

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

void stopEngine()
{
  encoder_1.setTarPWM(0);
  encoder_2.setTarPWM(0);
}
#pragma endregion

#pragma region CONFIG ENCODER-S-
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
#pragma endregion

#pragma region CALIBRATION
void goStraight(int speed = 100, bool firstRun = false)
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
    firstRun = false;
    zAngleGoal = gyro.getAngleZ();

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

bool spin(int speed, int targetAngle, bool firstRun = false)
{
  static double previousAngle = 0.0;
  static double totalAngle = 0.0;

  if (firstRun)
  {
    totalAngle = 0.0;
    previousAngle = gyro.getAngleZ();

    return false;
  }

  double currentAngle = gyro.getAngleZ();

  double difference = currentAngle - previousAngle;

  
  if (difference > 180)
  {
    difference -= 360;
  }
  else if (difference < -180)
  {
    difference += 360;
  }

  totalAngle += difference;
  previousAngle = currentAngle;

  if (targetAngle > 0)
  {
    encoder_1.setMotorPwm(speed);
    encoder_2.setMotorPwm(speed);

    return totalAngle >= targetAngle - TOLERANCE;
  }
  else
  {
    encoder_1.setMotorPwm(-speed);
    encoder_2.setMotorPwm(-speed);

    return totalAngle <= targetAngle + TOLERANCE;
  }
}

void lectureCapteurs()
{
  for (int i = 0; i < NB_IR; i++)
  {
    capteurs[i].valeurLue = ss.analogRead(i);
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
  for (int i = 0; i < NB_IR; i++)
  {
    if (capteurs[i].sur_ligne)
    {
      return false;
    }
  }

  return true;
}

void calibration()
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

void calibrationAutomatic()
{
  static bool firstRun = true;

  if (is_calibrated)
  {
    Serial.println("Déja calibré");
    return;
  }

  lectureCapteurs();
  calibration();

  if (spin(pivotingSpeed, circleAngle, firstRun))
  {
    stopEngine();

    is_calibrated = true;
    firstRun = true;

    Serial.println("Calibration terminée");
  }
  else
  {
    firstRun = false;
  }

}

double capteurLectureNormalisee(int index)
{
  int valeurLue = capteurs[index].valeurLue;
  int valeurMin = capteurs[index].valeurMin;
  int valeurMax = capteurs[index].valeurMax;

  if (valeurMax == valeurMin) return 0.0;

  return ((valeurLue - valeurMin) * 1000.0) / (valeurMax - valeurMin);
}

void normaliserValeurs()
{
  for (int i = 0; i < NB_IR; i++)
  {
    capteurs[i].valeurNormalisee = capteurLectureNormalisee(i);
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

float computePID(float position, float consigne = 0.0f)
{
  static float kp = 0.08;
  static float ki = 0.0;
  static float kd = 0.02;

  static float integral = 0;
  static float derivative = 0;
  static float lastError = 0;

  float error = position - consigne;

  integral += error;
  derivative = error - lastError;
  lastError = error;

  float output = kp * error + ki * integral + kd * derivative;

  return output;
}

void suivreLigne(float correction, int baseSpeed) {
  encoder_1.setMotorPwm(-baseSpeed - correction);
  encoder_2.setMotorPwm(baseSpeed - correction);
}

void lineFollowingTask(int baseSpeed)
{
  lectureCapteurs();
  normaliserValeurs();
  mettreAJourSurLigne();

  double position = calculerPositionLigne();
  double correction = computePID(position);

  suivreLigne(correction, baseSpeed);
}

#pragma endregion


void gyroTask()
{
  gyro.update();
}

void telemetryTask(unsigned long ct)
{
  static unsigned long lastTime = 0;
  const int rate = 1000;

  if (ct - lastTime < rate) return;
  lastTime = ct;

  unsigned long ts = ct;
  unsigned long chrono = elapsedTime;
  float gz = gyro.getAngleZ();
  int etat = currentState;
  int pwmL = encoder_1.getCurPwm();
  int pwmR = encoder_2.getCurPwm();
  int capt[NB_IR] = 
    {
      capteurs[0].valeurNormalisee, 
      capteurs[1].valeurNormalisee, 
      capteurs[2].valeurNormalisee, 
      capteurs[3].valeurNormalisee,
      capteurs[4].valeurNormalisee
    }
  ;
  int cp = 0;

  StaticJsonDocument<256> doc;

  doc["ts"] = ts;
  doc["chrono"] = chrono;
  doc["gz"] = gz;
  doc["etat"] = etat;

  JsonObject pwm = doc.createNestedObject("pwm");
  pwm["l"] = pwmL;
  pwm["r"] = pwmR;

  JsonArray captArr = doc.createNestedArray("capt");
  for (int i = 0; i < NB_IR; i++)
  {
    captArr.add(capt[i]);
  }

  serializeJson(doc, Serial);
  Serial.println();
}

float readDistance(unsigned long t)
{
  static unsigned long previousRead = 0;
  unsigned long rate = 100;
  static float lastResult = 0;

  if (t - previousRead >= rate)
  {
    previousRead = t;

    float distance = ultrasonicSensor.distanceCm();

    if (distance >= 0 && distance <= 400)
    {
      lastResult = distance;
    }
  }

  return lastResult;
}

void goTo(float d)
{
  float degree = (d * 360) / CIRC_WHEEL;
  
  encoder_1.moveTo(-degree);
  encoder_2.moveTo(degree);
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

bool junctionDetected()
{
  for (int i = 0; i < NB_IR; i++)
  {
    if (!capteurs[i].sur_ligne)
    {
      return false;
    }
  }

  return true;
}