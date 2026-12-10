part 1 robot session

#include <MeAuriga.h>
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

//typedef enum {MANUEL, AUTO, ARRET, CALIBRATION}
//typedef enum {AVANCER, RECULER, TOURNER_GAUCHE, TOUNER_DROITE, KLAXONNER}
typedef enum Mode {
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
Mode currentMode = ATTENTE;

struct Capteur
{
  int valeurMin = 1023;
  int valeurMax = 0;
  int valeurLue;
  int valeurNormalisee;
  int seuil;
  bool sur_ligne = false;
};
Capteur capteurs[NB_IR];

unsigned long currentTime = 0;
short speed = 100;
short pivotingSpeed = 85;
int semicircleAngle = 180;
int circleAngle = 360;

String cmd = "";
bool cmdReceived = false;

bool is_calibrated = false;
bool firstRunDemiTour = false;

#pragma region Configuration Encodeur-(s)- Moteur-(s)-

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

#pragma endregion

void encodersTask()
{
  encoder_1.loop();
  encoder_2.loop();
}

void gyroTask()
{
  gyro.update();
}

void setup() {
  // put your setup code here, to run once:
  attachInterrupt(encoder_1.getIntNum(), isr_process_encoder_1, RISING);
  attachInterrupt(encoder_2.getIntNum(), isr_process_encoder_2, RISING);

  ss.begin();
  gyro.begin();
  led.setpin(LEDPIN);

  Serial.begin(BAUDS);

  configureEncoders();
}

void loop() {
  put your main code here, to run repeatedly:
  encodersTask();
  gyroTask();
  currentTime = millis();

  if (cmdReceived)
  {
    cmd.trim();
    Serial.println("ICI");
    traiterCommande(cmd);

    cmd = "";
    cmdReceived = false;
  }

  if (currentMode == CALIBRATION)
  {

    if (calibrationAutomatic())
    {

        currentMode = ATTENTE;
        Serial.println("Calibration terminee !");
    }
  }

  if (is_calibrated)
  {
      if (currentMode == SUIVI_LIGNE)
      {
          LineFollowingTask();
      }
      else if (currentMode == DEMI_TOUR)
      {
          DemiTourTask();
      }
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

void traiterCommande(String commande)
{
  
  if (commande == "W")
  {
    Serial.println("J'ai exécuté W");
  }
  else if (commande == "A")
  {
    Serial.println("J'ai exécuté A");
  }
  else if (commande == "S")
  {
    Serial.println("J'ai exécuté S");
  }
  else if (commande == "D")
  {
    Serial.println("J'ai exécuté D");
  }
  else if (commande == "T")
  {
    Serial.println("J'ai exécuté T");
  }
  else if (commande == "E")
  {
    Serial.println("J'ai exécuté E");
  }
  else if (commande == "C")
  {
    Serial.println("J'ai exécuté C");
    if (!is_calibrated)
    {
        currentMode = CALIBRATION;
    }
    else
    {
        Serial.println("Robot déjà calibré");
    }
  }
  else if (commande == "GO")
  {
    Serial.println("J'ai exécuté GO");
     currentMode = SUIVI_LIGNE;
  }
  else if (commande == "STOP")
  {
    Serial.println("J'ai exécuté STOP");
    stopEngine();
    currentMode = ATTENTE;
  }
  else if (commande == "MAN")
  {
    Serial.println("J'ai exécuté MAN");
  }
  else if (commande.startsWith("p,"))
  {
    Serial.println("J'ai exécuté " + commande);
  }
  else if (commande.startsWith("l,"))
  {
    Serial.println("J'ai exécuté " + commande);
  }
  else
  {
    Serial.println("Commande inconnue");
  }
}

void serialEvent()
{
  if (Serial.available())
  {
    char inChar = (char)Serial.read();
    cmd += inChar;

    //cmd = Serial.readStringUntill('\n');

    if (inChar == '\n') // cmd.length() > 0
    {
      cmdReceived = true;
    }
  }
}

// Avancer tout droit
void goStraight(short speed = 100, bool firstRun = 0)
{
  static double zAngleGoal = 0.0;

  static double error = 0.0;
  static double sumError = 0.0;
  static double previousError = 0.0;

  static double correction = 0.0;

  const double kp = 3;
  const double ki = 0;
  const double kd = 1;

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

// Pivoter
// Params: vitesse, angle, flag
bool spin(short speed, int targetAngle, bool firstRun = false)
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

// Lecture des capteurs
void lectureCapteurs()
{
  for (int i = 0; i < NB_IR; i++)
  {
    capteurs[i].valeurLue = ss.analogRead(i);
  }
}

// Ajustement des valeurs Min et Max de chaque capteurs
void calibration()
{
  lectureCapteurs();

  for (int i = 0; i < NB_IR; i++)
  {
    int val = capteurs[i].valeurLue;

    if (val < capteurs[i].valeurMin)
      capteurs[i].valeurMin = val;

    if (val > capteurs[i].valeurMax)
      capteurs[i].valeurMax = val;

    capteurs[i].seuil = (capteurs[i].valeurMin + capteurs[i].valeurMax) / 2;
  }
}

// Calibration automatique
bool calibrationAutomatic()
{
  static bool firstRun = true;

  if (is_calibrated)
  {
    return true;
  }

  calibration();

  if (spin(pivotingSpeed, circleAngle, firstRun))
  {

    stopEngine();
    is_calibrated = true;
    firstRun = true;

    return true;
  }

  firstRun = false;
  return false;
}

// Normalisation des valeurs lues
double capteurLectureNormalisee(int index)
{
  int valeurLue = capteurs[index].valeurLue;
  int valeurMin = capteurs[index].valeurMin;
  int valeurMax = capteurs[index].valeurMax;

  if (valeurMax == valeurMin) return 0.0;

  return ((valeurLue - valeurMin) * 1000.0) / (valeurMax - valeurMin);
}

// Enregistrement des valeurs normalisées
void normaliserValeurs()
{
  for (int i = 0; i < NB_IR; i++)
  {
    capteurs[i].valeurNormalisee = capteurLectureNormalisee(i);
  }
}

// Détecter la position de la ligne
double calculerPositionLgne()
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

// Correction de la positon par rapport à la ligne
float computePID(float position, float consigne = 0.0f)
{
  static float kp = 0.2;
  static float ki = 0.0;
  static float kd = 0.05;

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

void suivreLigne(float correction) {
  encoder_1.setMotorPwm(-speed - correction);
  encoder_2.setMotorPwm(speed - correction);
}

bool lignePerdue() {
    for (int i = 0; i < NB_IR; i++) {
        if (capteurs[i].valeurLue < capteurs[i].seuil) {
            return false;
        }
    }

    return true;
}

void LineFollowingTask() {
    lectureCapteurs();
    
    if (lignePerdue())
    {
        stopEngine();

        currentMode = DEMI_TOUR;
        firstRunDemiTour = true;

        Serial.println("Ligne perdue : debut du demi-tour");

        return;
    }

    normaliserValeurs();

    double position = calculerPositionLgne();
    float correction = computePID(position);

    suivreLigne(correction);
}

void DemiTourTask()
{
    if (spin(pivotingSpeed, semicircleAngle, firstRunDemiTour))
    {
        stopEngine();

        firstRunDemiTour = true;

        currentMode = SUIVI_LIGNE;

    }
    else
    {
        firstRunDemiTour = false;
    }
}

void stopEngine()
{
  encoder_1.setMotorPwm(0);
  encoder_2.setMotorPwm(0);
}