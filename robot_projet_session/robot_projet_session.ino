#include <Adafruit_seesaw.h>
#include <MeAuriga.h>
#include <Wire.h>

#define ALL_LEDS 0
#define LEDNUM  12 // Auriga on-board light ring has 12 LEDs
#define LED_PIN 44

#define TRIG_PIN 3
#define ECHO_PIN 2
#define GYRO_ADDR 0x69
#define PULSE 9
const int buzzerPin = 45;
float RATIO = 39.267;
float DIAMETER =6.5;
#define DIST_WHEEL 155
float pi = 3.1416;
float circumference = DIAMETER * pi;
uint8_t currentPWM = 120;
bool debugMode = false;
bool buzzerMode = false;
bool generalFirstTime =false;
int distance=0;

unsigned long currentTime;

MeGyro gyro(0, GYRO_ADDR);
MeEncoderOnBoard encoderRight(SLOT1);
MeEncoderOnBoard encoderLeft(SLOT2);
MeRGBLed led( 0, LEDNUM );
MeUltrasonicSensor ultra(PORT_10);


enum RobotCommand {ARRET,FORWARD,BACKWARD,LEFT,RIGHT,BUZZER,};
RobotCommand currentCommand;

String input;

bool firstTime = true;
bool firstCalibration = true;

float distanceStock;

float targetRotations;
float targetPulses;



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
#define NB_IR 5


struct Capteur {
  int valeurLue;
  int valeurNormalisee;
  int valMin=1023;
  int valMax=0;
  int seuil;
  bool onLine = false;

};
Capteur capteurs[5];

Adafruit_seesaw ss;

int sensorValues[NB_IR];  // Tableau pour stocker les valeurs des capteurs


void setup() {
    Serial.begin(115200);

    if (!ss.begin()) {
        Serial.println("Erreur de connexion au LyneTracker");
        while (1);
    }
    setupEncoders();
  gyro.begin();
  led.setpin( LED_PIN );
  
  // targetRotations = distanceTravelCM / circumference;
  // targetPulses = targetRotations * PULSE * RATIO;
    Serial.println("Connexion réussie au LyneTracker!");


}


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

bool faireTourComplet(int turningAngle){
  //fonction ancien labo tourner 360;
  static bool first = true;
  static float startAngle = 0;
  static float zAngleGoal = 0;
  static double error = 0.0;
  static double previousError = 0.0;
  static double output = 0.0;
  //const int angleTarget = 357;
  const int turnSpeed = 40; 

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
    encoderLeft.setMotorPwm(currentPWM);
    encoderRight.setMotorPwm(currentPWM);
    first = true;
    return true;
  }
  else{

    return false;

  }
  
}
    //Faire tourner le robot
void calibrationAutomatique(){
  int turningAngle=356;
      if(!faireTourComplet(turningAngle)){
        calibrer();
      }
      else{
         firstCalibration = false;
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
   
   encoderLeft.setMotorPwm(currentPWM -adjustement );
    encoderRight.setMotorPwm(-currentPWM -adjustement);
}

float getCurrentPos(){
  float leftPulsPos = encoderLeft.getPulsePos();
  float rightPulsPos = encoderRight.getPulsePos();


  float leftDistanceCM  = (leftPulsPos  / (PULSE * RATIO)) * (DIAMETER * pi);
  float rightDistanceCM = (rightPulsPos / (PULSE * RATIO)) * (DIAMETER * pi);


  return (leftDistanceCM +rightDistanceCM)/2;
}
int distanceTask(unsigned long currentTime) {

  static unsigned long lastTime;
  static int newDistance;
  int rate = 50;

  if (currentTime - lastTime >= rate) {
    lastTime = currentTime;
    distance = ultra.distanceCm();
  }

  return distance;
}
void sensorTask(){

   for (int i = 0; i < NB_IR; i++) {
        sensorValues[i] = ss.analogRead(i);

        capteurs[i].valeurLue = sensorValues[i];
    }

}
void mission01(){
   float consigne = 0.0f; // Position centrale

    if(firstCalibration){
      calibrationAutomatique();
    }
    else{
    //logique prochaine note 
    //si 012 cest true pour angle gauche , 234 pour angle de droite pis 01234 pour le t qui sera en premier dans le if , cest pour sa que ya un on line chaque capteur et non un global
      if(isOnLine()){
          normaliserValeurs();

          // Calculer la position de la ligne
          float position = calculerPositionLigne();

          // Calculer l'ajustement à apporter à la trajectoire
          float adjustment = computePID(position, consigne);

          // Ajuster la trajectoire du robot en fonction de l'ajustement
          // Par exemple, ajuster la vitesse des moteurs
          suivreLigne(adjustment);

      }
      else{
            static bool turningBack = false;
            static bool doneTurn = false;

            if (!turningBack) {
              turningBack = true;
              doneTurn = false;
            }

            if (turningBack && !doneTurn) {
              doneTurn = faireTourComplet(180); // tourne de 180°
            }

            if (doneTurn) {
              turningBack = false;
              doneTurn = false;

            }
      }
    }

}
void changeSpeed(unsigned long currentTime){
 static unsigned long lastTime;

  if(currentTime-lastTime>=50){
    if(distance>=50){
      currentPWM = 120;
    }
    else{
      currentPWM = 60;
    }
  }
}

void loop() {
    unsigned long currentTime =millis();
    gyro.update();
    distance = distanceTask(currentTime);
    changeSpeed(currentTime);
    sensorTask();
    mission01();
   
}
