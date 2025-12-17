// //TODO:
// // checker comment faire chrono
// //seulement en ralentie le check si option de ligne en T sinon go forward cest comme sa que sa tourne pas si ya un embranchement
// // changer systeme de commande pour que sa prenne les strings sinon sa bug au nom complet

// //faire un goSetup qui fait le stop avec led et Start le chrono

// //faire un mission state qui va impacter les actions disponibles 

#include <Adafruit_seesaw.h>
#include <MeAuriga.h>
#include <Wire.h>
#include <ArduinoJson.h>

#define ALL_LEDS 0
#define LEDNUM 12  // Auriga on-board light ring has 12 LEDs
#define LED_PIN 44

#define TRIG_PIN 3
#define ECHO_PIN 2
#define GYRO_ADDR 0x69
#define PULSE 9
#define BUZZER_PIN 45
#define NB_IR 5
float RATIO = 39.267;
float DIAMETER = 6.5;
#define DIST_WHEEL 155
float pi = 3.1416;
float circumference = DIAMETER * pi;
uint8_t currentPWM = 100;
uint8_t missionPWM = 100;

uint8_t pwmLeft;
uint8_t pwmRIght;

bool debugMode = false;
bool generalFirstTime = false;
int StopDistance = 20;
int distance = 0;
unsigned long currentTime;
bool buzzerActive = false;
unsigned long lastBuzzerTime = 0;
bool buzzerState = false;
bool buzzerTogglePressed = false;
int avant[] = { 1, 2, 3, 5, 4 };
int back[] = { 12, 6, 7, 8, 9, 10, 11 };
int frontLeft[] = { 12, 1, 2, 3 };
int frontRight[] = { 3, 4, 5, 6 };
String lastCommand = "";
bool buttonPressed = false;
bool buttonLastState = false;
bool lightFirstTime = false;
bool firstCalibration = false;
float targetRotations;
float targetPulses;
float distanceTravelCM = 5;
bool goSetup = false;
unsigned long chronoStart=0;

int intersectionNumber = 0; // incremente chaque T

bool firstMissionSetup =true;

bool raceFinished = false;
bool raceManual =false;

int pwmCurrentLeft=0;
int pwmCurrentRight=0;



unsigned long finishedChrono =0;

MeGyro gyro(0, GYRO_ADDR);
MeEncoderOnBoard encoderRight(SLOT1);
MeEncoderOnBoard encoderLeft(SLOT2);


MeRGBLed led_ring(0, LEDNUM);
MeUltrasonicSensor ultra(PORT_10);

struct Capteur {
  int valeurLue;
  int valeurNormalisee;
  int valMin=1023;
  int valMax=0;
  int seuil;
  bool onLine = false;

};
Capteur capteurs[5];

int sensorValues[NB_IR];  // Tableau pour stocker les valeurs des capteurs

Adafruit_seesaw ss;


enum RobotCommand { 
  ARRET,
  FORWARD,
  BACKWARD,
  LEFT,
  RIGHT,
  CALIBRATION
};
RobotCommand currentCommand;

enum LineState {
  NORMAL_FOLLOWING,
  T_INTERSECTION,
  RIGHT_INTERSECTION,
  LEFT_INTERSECTION,
  TURNING,
  NOT_ON_LINE
};
LineState lineState = NORMAL_FOLLOWING;

enum RobotSpeed{
  CAREFULL,
  NORMAL_S
};
RobotSpeed speedState = CAREFULL;

enum SwitchState {
  START,
  NORMAL_SS
};
SwitchState SState = START;


enum RecupState {
  FOLLOWING,
  TURN,
  OUT_OF_LINE
};
RecupState recupere = FOLLOWING;


enum LivraisonState {
    FOLLOW_LINE,
    TURN_INTERSECTION,
    CHECK_WALL,
    CHECK_CULDESAC,
    CHECK_SECOND,
    PARKING 
};
LivraisonState livraison =FOLLOW_LINE ;


enum CarefullSubState {
  REGULAR,
  NO_LINE
   
};
CarefullSubState  carefullLineState = REGULAR;

enum MissionRobot {MISSION,NORMAL};
MissionRobot missionR= NORMAL;

enum MissionDeroulement {
  Manual,
  GOSETUP,
  RECUP,
  LIVRAISON
};
MissionDeroulement missionState = Manual;

//faire sub state pour fade et blink si jle veux  sa serait plus utile pis combiner avec un change state general sa irait bien

enum Light {
    _GREEN,
    _RED,
    _YELLOW,
    _ORANGE,
    _OFF,
    _MULTICOLOR
};
Light robotLight = _OFF;

enum GoSetup {
  ONE,
  TWO,
  THREE,
  GO
};
GoSetup Gsetup = GO;


enum AutoRobot { AUTO, NOT_AUTO,MANUEL };
AutoRobot autoR = NOT_AUTO;
String input;


void rightEncoderISR() {
  if (digitalRead(encoderRight.getPortB()) == 0)
    encoderRight.pulsePosMinus();
  else
    encoderRight.pulsePosPlus();
}

void leftEncoderISR() {
  if (digitalRead(encoderLeft.getPortB()) == 0)
    encoderLeft.pulsePosMinus();
  else
    encoderLeft.pulsePosPlus();
}

void setupEncoders() {
  attachInterrupt(encoderRight.getIntNum(), rightEncoderISR, RISING);
  attachInterrupt(encoderLeft.getIntNum(), leftEncoderISR, RISING);

  encoderRight.setPulse(PULSE);
  encoderLeft.setPulse(PULSE);
  encoderRight.setRatio(RATIO);
  encoderLeft.setRatio(RATIO);
  encoderRight.setPosPid(1.8, 0, 1.2);
  encoderLeft.setPosPid(1.8, 0, 1.2);
  encoderRight.setSpeedPid(0.18, 0, 0);
  encoderLeft.setSpeedPid(0.18, 0, 0);

  // Config PWM
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
}


void setup() {
  // Initialize serial communication
  Serial.begin(115200);
  setupEncoders();
  gyro.begin();
  led_ring.setpin(LED_PIN);
  pinMode(BUZZER_PIN, OUTPUT);
  if (!ss.begin()) {
         Serial.println("Erreur de connexion au LyneTracker");
        while (1);
     }
  targetRotations = distanceTravelCM / circumference;
  targetPulses = targetRotations * PULSE * RATIO;

  currentCommand = ARRET;
}

void loop() {
  currentTime = millis();
  distance = distanceTask(currentTime);

  robotTask(distance, currentTime);
  
  if(missionR == MISSION){
    missionTask(currentTime);
    sendJSONTask(currentTime);
  }

  ledTask(currentTime);
  debugPrintTask(currentTime);
  gyro.update();


}

#pragma region RobotTasks

void robotTask(int distance, unsigned long currentTime) {

  switch (autoR) {
    case NOT_AUTO:
      regularTask();
      break;

    case AUTO:
      autoTask(distance);
      break;
    case MANUEL:
      autoTask(distance);
    break;
  }
  buzzerTask(currentTime);
}


void regularTask() {

  switch (currentCommand) {
    case ARRET:
      arretTask();
      break;
    case BACKWARD:
      backwardTask();
      break;
    case RIGHT:
      rightTask();
      break;
    case LEFT:
      leftTask();
      break;
    case FORWARD:
      forwardTask();
      break;
    case CALIBRATION:
        calibrationAutomatique();
      break;
  }
}

void autoTask(int distance) {

  if (StopDistance >= distance) {

    setAutoMode(NOT_AUTO);
    currentCommand = ARRET;
  } else {
    forwardTask();
  }
}

void arretTask() {

  if (generalFirstTime) {
    encoderLeft.setMotorPwm(0);
    encoderRight.setMotorPwm(0);
    generalFirstTime = false;
  }
}

void forwardTask() {
  static double zAngleGoal = 0.0;
  static double error = 0.0;
  static double previousError = 0.0;
  static double output = 0;
  const double kp = 10;  //6.75 de base
  const double kd = 1.0;

  if (generalFirstTime) {
    zAngleGoal = gyro.getAngleZ();
    encoderLeft.setMotorPwm(currentPWM);
    encoderRight.setMotorPwm(-currentPWM);
    generalFirstTime = false;
    return;
  }
  error = gyro.getAngleZ() - zAngleGoal;
  output = kp * error + kd * (error - previousError);
  previousError = error;

  encoderLeft.setMotorPwm(currentPWM - output);
  encoderRight.setMotorPwm(-currentPWM - output);
}


void backwardTask() {
  static double zAngleGoal = 0.0;
  static double previousError = 0.0;
  static double output = 0;
  const double kp = 10;  //6.75 de base
  const double kd = 1.0;
  static double error = 0.0;


  if (generalFirstTime) {
    zAngleGoal = gyro.getAngleZ();
    encoderLeft.setMotorPwm(-currentPWM);
    encoderRight.setMotorPwm(currentPWM);
    generalFirstTime = false;
    return;
  }

  error = gyro.getAngleZ() - zAngleGoal;
  output = kp * error + kd * (error - previousError);
  previousError = error;

  encoderLeft.setMotorPwm(-currentPWM - output);
  encoderRight.setMotorPwm(currentPWM - output);
}

void rightTask() {


  if (generalFirstTime) {
    encoderLeft.setMotorPwm(0);
    encoderRight.setMotorPwm(0);
    generalFirstTime = false;
  }

  encoderLeft.setMotorPwm(currentPWM);
  encoderRight.setMotorPwm(currentPWM);
}

void leftTask() {


  if (generalFirstTime) {
    encoderLeft.setMotorPwm(0);
    encoderRight.setMotorPwm(0);
    generalFirstTime = false;
  }
  encoderLeft.setMotorPwm(-currentPWM);
  encoderRight.setMotorPwm(-currentPWM);
}

#pragma endregion

//_MULTICOLOR

void ledLoopTask()
{
  static float j;
  static float f;
  static float k;
  
  for (uint8_t t = 0; t < LEDNUM; t++ )
  {
    uint8_t red	= 8 * (1 + sin(t / 2.0 + j / 4.0) );
    uint8_t green = 8 * (1 + sin(t / 1.0 + f / 9.0 + 2.1) );
    uint8_t blue = 8 * (1 + sin(t / 3.0 + k / 14.0 + 4.2) );
    led_ring.setColorAt( t, red, green, blue );
  }
  led_ring.show();

  j += random(1, 6) / 6.0;
  f += random(1, 6) / 6.0;
  k += random(1, 6) / 6.0;
}


void ledTask(unsigned long currentTime) {
  static unsigned long lastBlink = 0;
  static bool blinkFlag = false;
  int blinkRate = 300;
  int frontLed = 5;
  int backLed = 7;
  int headLight = 4;
  static unsigned long lastTime;
  int refreshRate = 75;

  if (currentTime - lastBlink >= blinkRate) {
    lastBlink = currentTime;
    blinkFlag = !blinkFlag;
  }
  if (currentTime - lastTime >= refreshRate) {
    lastTime = currentTime;
      if(robotLight ==_MULTICOLOR){
        ledLoopTask();

      }

    //A refaire

    // if (autoR == NOT_AUTO) {
    //   switch (currentCommand) {
    //     case ARRET:
    //        if(lightFirstTime){
    //           lightFirstTime = false;
    //           for (int i = 0; i < backLed; i++) {
    //             led_ring.setColor(back[i], 255, 0, 0);
    //           }
    //         }
    //       break;

    //     case BACKWARD:
    //        if(lightFirstTime){
    //           led_ring.setColor(0, 0, 0, 0);
    //           lightFirstTime = false;
    //        }
          
    //       break;

    //     case RIGHT:

    //       if (blinkFlag) {
    //         for (int i = 0; i < headLight; i++) {
    //           led_ring.setColor(frontRight[i], 100, 50, 0);
    //         }
    //       } else {
    //          for (int i = 0; i < headLight; i++) {
    //           led_ring.setColor(frontRight[i], 100, 50, 0);
    //         }
    //       }
    //       break;

    //     case LEFT:
    //       if (blinkFlag) {
    //         for (int i = 0; i < headLight; i++) {
    //           led_ring.setColor(frontLeft[i], 100, 50, 0);
    //         }
    //       } else {
    //          for (int i = 0; i < headLight; i++){
    //           led_ring.setColor(frontLeft[i], 100, 50, 0);
    //         }
    //       }
    //       break;

    //     case FORWARD:
    //         if(lightFirstTime){
    //             led_ring.setColor(0, 0, 0, 0);
    //             lightFirstTime = false;
    //         }
    //       break;

    //     default:
    //       break;
    //   }
    // } else {

    //   if (blinkFlag) {
    //     ledAction(50, 50, 0);
    //   } else {
    //     ledAction(0, 0, 0);
    //   }
    // }

    led_ring.show();
  }
}



#pragma region SerialEvent 


void serialEvent() {
  static String receivedData = "";

  if (!Serial.available()) return;

  receivedData = Serial.readStringUntil('\n');
  parseData(receivedData);
}

/**
  Fonction servant à analyser les données reçues.
  "parse" veut dire analyser
*/
void parseData(String& receivedData) {
  bool isFromBLE = false;  // Indicateur de source des données

  if (receivedData.length() >= 2) {
    // Vérifier si les deux premiers octets sont 0xFF55 (BLE)
    if ((uint8_t)receivedData[0] == 0xFF && (uint8_t)receivedData[1] == 0x55) {
      isFromBLE = true;
      // Supprimer les deux premiers octets
      receivedData.remove(0, 2);
    }
    // Vérifier si les deux premiers caractères sont "!!" (Moniteur Série)
    else if (receivedData.startsWith("!!")) {
      // Supprimer les deux premiers caractères
      receivedData.remove(0, 2);
    } else {
      // En-tête non reconnue
      Serial.print(F("Données non reconnues : "));
      Serial.println(receivedData);
      return;
    }
  } else {
    Serial.print(F("Données trop courtes : "));
    Serial.println(receivedData);
    return;
  }

  // Découpage de la commande et des paramètres
  int firstComma = receivedData.indexOf(',');


  if (firstComma == -1) {
    // Pas de virgule, donc c'est une commande sans paramètres
    handleCommand(receivedData);
  } else {
    // Il y a des paramètres
    String command = receivedData.substring(0, firstComma);
    String params = receivedData.substring(firstComma + 1);
    handleCommandWithParams(command, params);
  }
}
#pragma endregion 

#pragma region Command

//Fonction pour gérer une commande sans paramètres
void handleCommand(String command) {
  // Utilisation d'un switch pour les commandes sans paramètres
  if (lastCommand != command) {
    lastCommand = command;
  }

  char cmd = command[0];
  switch (cmd) {

    case 'd':
      debugMode = !debugMode;
      break;

    case 'K':
      buzzerActive = true;
      buzzerTogglePressed = true;
      break;

    case 'F':
      setCommand(FORWARD);
      break;
    case 'L':
      setCommand(LEFT);
      break;
    case 'B':
      setCommand(BACKWARD);
      break;
    case 'R':
      setCommand(RIGHT);
      break;
    case 'S':
      setCommand(ARRET);
      break;
    case 'C':
      setCommand(CALIBRATION);
      break;
    case 'G':
       missionR = MISSION;
       missionState =GOSETUP;
      break;
    case 'A':
       missionR = NORMAL;
      break;
    case 'M':
        raceManual = true;
      break;
    

    default:
      Serial.print(F("Commande inconnue sans paramètres : "));
      Serial.println(command);
      break;
  }
  if (cmd != 'K') {
    buzzerActive = false;
    buzzerTogglePressed = false;
  }
}


// Fonction pour gérer une commande avec paramètres
void handleCommandWithParams(String command, String params) {

  // char cmd = command[0];
  command.trim();
  params.trim();
  if (lastCommand != command) {
    lastCommand = command;
  }

  // on isole juste la partie avant la première virgule (au cas où tu reçois "AUTO,50")
  int firstComma = command.indexOf(',');
  if (firstComma != -1) {
    command = command.substring(0, firstComma);
  }
  if (command == "l") {
    commandLight(params);
  } else if (command == "p") {
    changeSpeed(params);
  } else if (command == "AUTO") {
    autoBegin(params);
  } else {
    Serial.print(F("Commande inconnue avec paramètres : "));
    Serial.print(command);
    Serial.print(F(", "));
    Serial.println(params);
  }
}

void changeSpeed(String param) {
  int newSpeed = param.toInt();
  if (newSpeed >= 0 && newSpeed <= 255) {
    currentPWM = newSpeed;
    Serial.print(F("Vitesse PWM changée à : "));
    Serial.println(currentPWM);
  } else {
    Serial.println(F("Valeur de vitesse invalide (0–255)"));
  }
}

void autoBegin(String param) {
  int min = 10;
  int max = 300;

  if (min <= param.toInt() && max >= param.toInt()) {
    StopDistance = param.toInt();
    setAutoMode(AUTO);
  } else {
    Serial.println("sa la raté le auto");
  }
}


void ledAction(int r, int g, int b) {
  led_ring.setColor(r, g, b);
  led_ring.show();
}

void ledAction(int idx, int r, int g, int b) {
  // Mettre à jour la couleur de toutes les LEDs de l'anneau
  if (idx == 0) {
    led_ring.setColor(r, g, b);
  } else {
    led_ring.setColorAt(idx, r, g, b);
  }

  led_ring.show();
}

void commandLight(String params) {
  int commaCount = countCharOccurrences(params, ',');

  // Vérifie le nombre de paramètres en comptant les virgules
  if (commaCount == 2) {
    // Trois paramètres (r, g, b) pour définir toute la couleur de l'anneau
    int r = params.substring(0, params.indexOf(',')).toInt();
    params = params.substring(params.indexOf(',') + 1);
    int g = params.substring(0, params.indexOf(',')).toInt();
    int b = params.substring(params.indexOf(',') + 1).toInt();

    ledAction(r, g, b);  // Appel pour affecter l'ensemble de l'anneau
  } else if (commaCount == 3) {
    // Quatre paramètres (idx, r, g, b) pour définir une LED spécifique
    int idx = params.substring(0, params.indexOf(',')).toInt();
    params = params.substring(params.indexOf(',') + 1);
    int r = params.substring(0, params.indexOf(',')).toInt();
    params = params.substring(params.indexOf(',') + 1);
    int g = params.substring(0, params.indexOf(',')).toInt();
    int b = params.substring(params.indexOf(',') + 1).toInt();

    ledAction(idx, r, g, b);  // Appel pour affecter une LED spécifique
  } else {
    Serial.println(F("Commande lumière invalide"));
  }
}

#pragma endregion

#pragma region HELPERS
int countCharOccurrences(const String& str, char ch) {
  int count = 0;
  for (int i = 0; i < str.length(); i++) {
    if (str[i] == ch) {
      count++;
    }
  }
  return count;
}
#pragma endregion

int distanceTask(unsigned long currentTime) {

  static unsigned long lastTime;
  static int newDistance;
  static int rate = 70;
  const int seuilDistance =80;

  if (currentTime - lastTime >= rate) {
    lastTime = currentTime;
    distance = ultra.distanceCm();

    if(distance<=seuilDistance){
        rate = 50;
    }
    else if (distance>=seuilDistance){
        rate = 200;
    }
  }

  return distance;
}

void setCommand(RobotCommand newCommand) {
  if (newCommand != currentCommand) {
    currentCommand = newCommand;
    generalFirstTime = true;
    lightFirstTime = true;
  }
}
void setAutoMode(AutoRobot newMode) {
  if (newMode != autoR) {
    autoR = newMode;
    generalFirstTime = true;
  }
}

void buzzerTask(unsigned long currentTime) {

  if (buzzerActive) {
    analogWrite(BUZZER_PIN, 100);
    return;
  }

  if (currentCommand == BACKWARD) {
    unsigned long interval = 300;
    if (currentTime - lastBuzzerTime >= interval) {
      lastBuzzerTime = currentTime;
      buzzerState = !buzzerState;
      analogWrite(BUZZER_PIN, buzzerState ? 100 : 0);
    }
  } else {

    analogWrite(BUZZER_PIN, 0);
  }
}

void debugPrintTask(unsigned long currentTime) {
  static unsigned long lastTime = 0;
  int rate = 200;

  if (currentTime - lastTime >= rate) {
    lastTime = currentTime;
    if (debugMode) {

      if (autoR == AUTO) {
        Serial.println("EN auto");
        Serial.print("Distance de stop");
        Serial.println(StopDistance);
        Serial.print("Distance detecté :");
        Serial.println(distance);
      } else {
        Serial.print("Vitesse en pwm:");
        Serial.println(currentPWM);
        Serial.print("Buzzer ");
        Serial.println(buzzerActive ? "activé" : "désactivé");
        Serial.print("missionR = ");
        Serial.println(missionR);
        Serial.print("missionState = ");
        Serial.println(missionState);
         Serial.print("lineState= ");
        Serial.println(lineState);
      }
      Serial.print("Derniere commande : ");
      Serial.println(lastCommand);
    }
  }
}

void checkButton(bool currentState) {
  if (currentState && !buttonLastState) {

    buzzerActive = !buzzerActive;
  }
  buttonLastState = currentState;
}

#pragma region  FollowLine


void calibrer(){

    for (int i = 0; i < NB_IR; i++) {
        sensorValues[i] = ss.analogRead(i);

        capteurs[i].valeurLue = sensorValues[i];

        if(capteurs[i].valeurLue<capteurs[i].valMin   ){
            capteurs[i].valMin = capteurs[i].valeurLue;

        }
        if(capteurs[i].valeurLue>capteurs[i].valMax   ){
            capteurs[i].valMax = capteurs[i].valeurLue;

        }
      capteurs[i].seuil = (capteurs[i].valMax +capteurs[i].valMin )/2;
    }
}
    // Voir l'exemple précédent

bool faireTour(int turningAngle){
  //fonction ancien labo tourner 360;
  static bool first = true;
  static float startAngle = 0;
  static float zAngleGoal = 0;
  static double error = 0.0;
  static double previousError = 0.0;
  static double output = 0.0;
  //const int angleTarget = 357;
  const int turnSpeed = 45;

  const double kp = 1.0;  // proportionnel (plus haut = plus réactif, risque d’oscillation)
  const double kd = 0.5;  // dérivé (plus haut = stabilise, ralentit la réaction)
  const float angleMargin = 2.0;  // tolérance d’angle en degrés

  if (first) {
    first = false;
    encoderLeft.setMotorPwm(turnSpeed);
    encoderRight.setMotorPwm(turnSpeed);

    zAngleGoal = gyro.getAngleZ() + turningAngle;
    startAngle = gyro.getAngleZ();

  }


  error = gyro.getAngleZ() - zAngleGoal;
 output = kp * error + kd * (error - previousError);
 output = constrain(output, -turnSpeed, turnSpeed);


  previousError = error;

  encoderLeft.setMotorPwm(turnSpeed - output);
  encoderRight.setMotorPwm(turnSpeed - output);

  float currentAngle = gyro.getAngleZ();
  float deltaAngle = currentAngle - zAngleGoal;

  if (deltaAngle > 180) deltaAngle -= 360;
  if (deltaAngle < -180) deltaAngle += 360;

  bool finished = fabs(deltaAngle) <= angleMargin;

  if (finished) {
    encoderLeft.setMotorPwm(missionPWM);
    encoderRight.setMotorPwm(missionPWM);
    first = true;
    return true;
  }
  else{

    return false;

  }

}

bool faireAvance(float cm) {
  static bool first = true;
  static float startPos = 0;
  static float targetPos = 0;

  if (first) {
    first = false;
    startPos = getCurrentPos();
    targetPos = startPos + cm;
  }

  double kp = 7;
  double kd = 1;
  static double previousError = 0;
  double error = gyro.getAngleZ();  
  double output = kp * error + kd * (error - previousError);
  previousError = error;

  encoderLeft.setMotorPwm( missionPWM - output );
  encoderRight.setMotorPwm( -missionPWM - output );

  float currPos = getCurrentPos();

  if (currPos >= targetPos) {
    encoderLeft.setMotorPwm(0);
    encoderRight.setMotorPwm(0);
    first = true;         
    return true;         
  }

  return false;          
}


void calibrationAutomatique(){

  if(generalFirstTime){
      if(!faireTour(356)){
        calibrer();
      }
      else{
         generalFirstTime = false;
         setCommand(ARRET);
      }
  }

}

float computePID(float position, float consigne = 2.0f) {
    // Ajuster les coefficients selon vos besoins
    static float kp = 0.65; // Coefficient proportionnel  //o.65 sa marche avec roue de coté
    static float ki = 0.01; // Coefficient intégral
    static float kd = 0.01; // Coefficient dérivé

    static float integral = 0;
    static float derivative = 0;
    static float lastError = 0;

    float error = position - consigne;

    integral += error;

    // Adapter cette valeur selon les besoins de votre application
    const float integralLimit = 1000;

    // Limiter l'intégrale pour éviter l'emballement intégral
    integral = constrain(integral, -integralLimit, integralLimit);

    derivative = error - lastError;
    lastError = error;

    float output = kp * error + ki * integral + kd * derivative;

    return output;
}


// un capteur pas true == false
bool isTotalyOnLine() {
  bool detected = true;

  for (int i = 0; i < NB_IR; i++) {

    capteurs[i].onLine = (capteurs[i].valeurLue < capteurs[i].seuil);

    if (!capteurs[i].onLine) {
      detected = false;
    }
  }

  return detected;
}
// un capteur true == true
bool isOnLine() {
  bool detected = false;

  for (int i = 0; i < NB_IR; i++) {

    capteurs[i].onLine = (capteurs[i].valeurLue < capteurs[i].seuil);

    if (capteurs[i].onLine) {
      detected = true;
    }
  }

  return detected;
}
bool seenRight(){
  bool detected = false;

  for (int i = 0; i < NB_IR; i++) {

    capteurs[i].onLine = (capteurs[i].valeurLue < capteurs[i].seuil);

    if (capteurs[2].onLine&&capteurs[3].onLine&&capteurs[4].onLine) {
      detected = true;
    }
  }
  return detected;
}

void missionSpeedMod(){
  int MissionSeuil = 50;
  if(distance <=MissionSeuil){
      speedState = CAREFULL;
      missionPWM = 70; //50 base
  }
  else{
    missionPWM = 110; //100 base
     speedState = NORMAL_S;
  }

}

float calculerPositionLigne(){
   float numerateur = 0;
   float denominateur = 0;

  for(int i=0;i<NB_IR;i++){
    numerateur += capteurs[i].valeurNormalisee * (i - 2);
    denominateur += capteurs[i].valeurNormalisee;
  }
  return numerateur / denominateur * 1000;
}

float capteurLectureNormalisee(int index){
    return ((capteurs[index].valeurLue - capteurs[index].valMin) * 1.0) / (capteurs[index].valMax - capteurs[index].valMin) * 1000.0;
}
void normaliserValeurs(){
    for(int i=0;i<NB_IR;i++) {
        capteurs[i].valeurNormalisee = capteurLectureNormalisee(i);
    }
}

void suivreLigne(float adjustement){

   encoderLeft.setMotorPwm(missionPWM -adjustement );
    encoderRight.setMotorPwm(-missionPWM -adjustement);
}


void sensorTask(){

   for (int i = 0; i < NB_IR; i++) {
        sensorValues[i] = ss.analogRead(i);

        capteurs[i].valeurLue = sensorValues[i];
    }

}
float getCurrentPos(){
  float leftPulsPos = encoderLeft.getPulsePos();
  float rightPulsPos = encoderRight.getPulsePos();


  float leftDistanceCM  = (leftPulsPos  / (PULSE * RATIO)) * (DIAMETER * pi);
  float rightDistanceCM = (rightPulsPos / (PULSE * RATIO)) * (DIAMETER * pi);


  return (leftDistanceCM +rightDistanceCM)/2;
}

//enlever le turning pour final car cest inutil

bool noneOnLine(){
  bool detected = true;

  for (int i = 0; i < NB_IR; i++) {

    capteurs[i].onLine = (capteurs[i].valeurLue < capteurs[i].seuil);

    if (capteurs[i].onLine) {
      detected = false;
    }
  }

  return detected;
}

bool goUntil(int cm){
  static double zAngleGoal = 0.0;
  static double error = 0.0;
  static double previousError = 0.0;
  static double output = 0;
  static bool first = true;
  double kp = 7;
  double kd = 1;

  if (first) {
    zAngleGoal = gyro.getAngleZ();
    encoderLeft.setMotorPwm(missionPWM);
    encoderRight.setMotorPwm(-missionPWM);
     first = false;
  
  }
  error = gyro.getAngleZ() - zAngleGoal;
  output = kp * error + kd * (error - previousError);
  previousError = error;

  encoderLeft.setMotorPwm( missionPWM - output );
  encoderRight.setMotorPwm( -missionPWM - output );

  if (distance <= cm) {
    encoderLeft.setMotorPwm(0);
    encoderRight.setMotorPwm(0);
    first = true;         
    return true;         
  }

  return false;   
}

bool goWithTime(unsigned long ct,unsigned long rate){
  static double zAngleGoal = 0.0;
  static double error = 0.0;
  static double previousError = 0.0;
  static double output = 0;
  static bool first = true;
  double kp = 7;
  double kd = 1;
  static unsigned long futureEntree = 0; 


  if (first) {
    zAngleGoal = gyro.getAngleZ();
    futureEntree = ct+rate;
    encoderLeft.setMotorPwm(missionPWM);
    encoderRight.setMotorPwm(-missionPWM);
     first = false;
  
  }
  error = gyro.getAngleZ() - zAngleGoal;
  output = kp * error + kd * (error - previousError);
  previousError = error;

  encoderLeft.setMotorPwm( missionPWM - output );
  encoderRight.setMotorPwm( -missionPWM - output );

  if ( futureEntree >=ct ) {
    return false;         
  }

    encoderLeft.setMotorPwm(0);
    encoderRight.setMotorPwm(0);
    first = true;         
  return true;   
}

void checkLineState(){

    if (isTotalyOnLine() ) {
        lineState = T_INTERSECTION;
    } else if (seenRight() ) {
        lineState = RIGHT_INTERSECTION;
    } else if (isOnLine()) {
        lineState = NORMAL_FOLLOWING;
    } else if (noneOnLine()) {
        lineState = NOT_ON_LINE; 
    }
}


void forward() {
  static double zAngleGoal = 0.0;
  static double error = 0.0;
  static double previousError = 0.0;
  static double output = 0;
  double kp = 7;
  double kd = 1;


  if (generalFirstTime) {
    zAngleGoal = gyro.getAngleZ();
    encoderLeft.setMotorPwm(missionPWM);
    encoderRight.setMotorPwm(-missionPWM);
    generalFirstTime = false;
    return;
  }
  error = gyro.getAngleZ() - zAngleGoal;
  output = kp * error + kd * (error - previousError);
  previousError = error;

  encoderLeft.setMotorPwm(missionPWM - output);
  encoderRight.setMotorPwm(-missionPWM - output);
}



void missionTask(unsigned long ct) {
    static unsigned long futureStart;
    const int futureTime = 3000;
    const int firstSeuil = 1000;
    static bool ledOut = false;
    static unsigned long closeLed = 1000;
    static bool turningBack = false;
    static bool doneTurn = false;
    static bool enteringIntersection ;
    static bool enteringGo = false;
    const float consigne = 0.0f;
    static unsigned long futurChrono = 0;

    const int seuilColis = 20;
    const int seuilIntersection = 40;
    int carefullSeuil = 30;
    float pos;
    float adjust;
    const int ledMin = 5; 
    const int lastStop=10;

    sensorTask();
    checkLineState();
    missionSpeedMod();

    finishedChrono = ct;

    switch (missionState) {
        case GOSETUP:
            if (firstMissionSetup) {
                futureStart = ct + futureTime;
                Gsetup = THREE;
                firstMissionSetup = false;
            }
            else if (futureStart - ct <= 3000 && Gsetup == THREE) {
                led_ring.setColor(0, 20, 0, 0);
                Gsetup = TWO;
            }
            else if (futureStart - ct <= closeLed && Gsetup == TWO) {
                Gsetup = ONE;
                led_ring.setColor(0, 20, 15, 0);
            }
            else if (ct >= futureStart && Gsetup == ONE) {
                led_ring.setColor(0, 0, 20, 0);

                futurChrono = ct + closeLed;
                Gsetup = GO;
                missionState = RECUP;
                chronoStart = ct;
                SState = START;       
            }

            led_ring.show();
            break;
        case RECUP:

            if (futurChrono <= ct && SState == START) {
                ledOut = false;
                led_ring.setColor(0, 0, 0, 0);
                led_ring.show();
            }
            if (SState == START) {
                static bool firstRecup = true;
                static bool seenOnce = false;
                if (lineState != NOT_ON_LINE ) { //  lineState == T_INTERSECTION
                    seenOnce = true;      
                }
                if (seenOnce) {

                    if (!enteringIntersection) {
                        enteringIntersection = goWithTime(ct,200);
                    }
                    else if(enteringIntersection) {
                        if (!turningBack) {
                            turningBack = true;
                            doneTurn = false;
                        }
                        if (!doneTurn) {
                            doneTurn = faireTour(90);
                        }
                        if (doneTurn) {
                            turningBack = false;
                            doneTurn = false;
                            enteringIntersection = false;
                            seenOnce = false;
                            SState = NORMAL_SS;
                            firstRecup = true;
                             intersectionNumber++; // A/1 sur 6
                             ledAction(ledMin+intersectionNumber,50,0,50);
                        }
                    }
                }

                else if (!seenOnce && lineState == NOT_ON_LINE) {

                    if (firstRecup) {
                        firstRecup = false;
                        generalFirstTime = true;
                    }
                
                    forward();
                }
            }
            else if (SState == NORMAL_SS) {

                if (lineState == NORMAL_FOLLOWING) {
                    normaliserValeurs();
                    pos = calculerPositionLigne();
                    adjust = computePID(pos, consigne);
                    suivreLigne(adjust);
                }
                else if (lineState == NOT_ON_LINE && distance > seuilColis && recupere !=TURN ) {
                    static bool firstTime = true;
                      if(firstTime){
                        generalFirstTime =true;
                        firstTime =false;
                      }
                        forward();
                        recupere = OUT_OF_LINE;
                }
                else if (lineState == NOT_ON_LINE && distance <= seuilColis && recupere ==OUT_OF_LINE) {
                      recupere =TURN;
                }
                else if(recupere ==TURN){
                    if (!turningBack) {
                        turningBack = true;
                        doneTurn = false;
                    }

                    if (!doneTurn) {
                        doneTurn = faireTour(180);
                       
                    }

                    if (doneTurn) {
                        turningBack = false;
                        doneTurn = false;
                        missionState = LIVRAISON;
                        recupere = OUT_OF_LINE;
                        SState = START;
                        intersectionNumber++; //B
                         ledAction(ledMin+intersectionNumber,50,0,50);
                    }


                }
                else {
                    encoderLeft.setMotorPwm(0);
                    encoderRight.setMotorPwm(0);
                }
            }

            break;

        case LIVRAISON: {

            static bool firstLivraison = true;
            static bool turning = false;

            if (SState == START) {

                if (firstLivraison) {
                    firstLivraison = false;
                    generalFirstTime = true;
                }
                forwardTask();
                if(lineState ==NORMAL_FOLLOWING ){
                  SState = NORMAL_SS; 
                }
            }
            else if (SState == NORMAL_SS) {

                if (lineState == T_INTERSECTION || livraison == TURN_INTERSECTION) {

                    livraison = TURN_INTERSECTION;

                    if (!enteringIntersection) {
                        enteringIntersection =  goWithTime(ct,200);
                    }
                    else {

                        if (!turningBack) {
                            turningBack = true;
                            doneTurn = false;
                        }

                        if (!doneTurn) {
                            doneTurn = faireTour(90);
                        }

                        if (doneTurn) {
                            turningBack = false;
                            doneTurn = false;
                            enteringIntersection = false;
                            livraison = CHECK_WALL;
                            intersectionNumber++; //C-D-E
                            ledAction(ledMin+intersectionNumber,50,0,50);
                        }
                    }
                }

                else if (livraison == CHECK_WALL || livraison == CHECK_SECOND) {

                    if (distance <= carefullSeuil) {
                        if (livraison == CHECK_WALL) livraison = CHECK_CULDESAC;
                        if (livraison == CHECK_SECOND) livraison = PARKING;
                    }
                    else {
                        livraison = FOLLOW_LINE;
                    }
                }
                else if (livraison == CHECK_CULDESAC ) { 

                    if (!turningBack) {
                        turningBack = true;
                        doneTurn = false;
                    }

                    if (!doneTurn) {
                        doneTurn = faireTour(180);
                    }

                    if (doneTurn) {
                        turningBack = false;
                        doneTurn = false;
                        livraison = CHECK_SECOND;
                    }
                }
                else if (livraison == PARKING) {
                    if (!turningBack) {
                        turningBack = true;
                        doneTurn = false;
                    }
                    if (!doneTurn) {
                        doneTurn = faireTour(90);
                    }
                    if (doneTurn) {
                        turningBack = false;
                        doneTurn = false;
                        missionState = Manual;
                       
                    }
                }
                else if (lineState == NORMAL_FOLLOWING) {
                    normaliserValeurs();
                    pos = calculerPositionLigne();
                    adjust = computePID(pos, consigne);
                    suivreLigne(adjust);
                }
                
            }

            break;
        }

        case Manual:

          static bool firstManuel =true;
          static bool secondOption =true;
            if(raceManual && autoR != MANUEL){
              raceManual =false;
              autoR = MANUEL;
              intersectionNumber++; 
              ledAction(ledMin+intersectionNumber,50,0,50);   
            }
            if(autoR == MANUEL && raceManual ==false){
                missionR = NORMAL;
                firstManuel=false; 
                robotLight =_MULTICOLOR;

                if(secondOption){
                  finishedChrono = ct;
                  secondOption =false;
                }

            }

            break;
    }
}

void sendRobotJSON(unsigned long ct) {

    StaticJsonDocument<256> doc;

    doc["ts"] = ct;
    doc["gz"] = gyro.getAngleZ();
    doc["etat"] = intersectionNumber; //changer pour checkpoint

    if(finishedChrono ==0){
       doc["chrono"] = ct -chronoStart;
    }
    else{
       doc["chrono"] = finishedChrono -chronoStart;
    }
   

    JsonObject pwm = doc.createNestedObject("pwm");
    pwm["l"] = pwmCurrentLeft;
    pwm["r"] = pwmCurrentRight;

    JsonArray capt = doc.createNestedArray("capt");
    for (int i = 0; i < 5; i++) {
        capt.add(sensorValues[i]);  
    }

    serializeJson(doc, Serial);
    Serial.println();
}

void sendJSONTask(unsigned long ct) {
    static unsigned long lastSend = 0;

    if (ct - lastSend >= 1000) {
        lastSend =ct;
        sendRobotJSON(ct);
    }
}

#pragma endregion