#include <MeAuriga.h>
#include <Wire.h>
#include <Adafruit_seesaw.h>
#include <ArduinoJson.h>

#pragma region Configuration

#define INVERSER_CAPTEURS false
#define PREMIER_VIRAGE_DROITE false

const int LEDS_DEVANT[6] = {10, 11, 12, 1, 2, 3};
const int LEDS_DERRIERE[6] = {4, 5, 6, 7, 8, 9};

#define LEDNUM 12
#define LED_PIN 44
#define BUZZER_PIN 45

#define NB_CAPTEURS 5
#define SEUIL_NOIR 200
#define BRUIT_CAPTEUR 50
#define SEUIL_VUE 250
#define ETENDUE_MIN 150

#define KP 0.1
#define KI 0.01
#define KD 0.01
#define INTEGRAL_LIMIT 1000

#define DIAMETRE_ROUE 64.0
#define ENTRAXE 170

#define VITESSE_DEFAUT 100
#define VITESSE_PIVOT 90
#define VITESSE_LENTE 90
#define PWM_DEPART 50
#define RAMPE_PWM 4

#define DIST_BOITE_CP_A 50
#define DIST_BOITE_COLIS 20
#define DIST_SIGNALISATION 40
#define DIST_BLOQUE 30
#define DIST_STATIONNEMENT 12
#define DIST_CP_F 10
#define NB_MESURES_CP_F 3

#define DISTANCE_CENTRAGE_MM 70
#define DELAI_MESURE_MS 250
#define DUREE_KLAXON_MS 300
#define DUREE_CP_A_MS 3000
#define TIMEOUT_STATIONNEMENT_MS 2500
#define DELAI_IGNORER_OBJET_MS 800
#define DELAI_PERTE_MS 400
#define DELAI_PIVOT_PERTE_MS 30
#define NB_CAPTEURS_T 3
#define FENETRE_T_MS 120
#define FENETRE_T_ATTENTIF_MS 350

#define TOLERANCE_ANGLE 4
#define ANTICIPATION_ANGLE 5
#define ANGLE_RALENTIR 35
#define VITESSE_PIVOT_FIN 60
#define ANGLE_BALAYAGE 45
#define ANGLE_CALIBRATION 360
#define GYRO_MIN_ATTENDU 10

#pragma endregion

#pragma region Materiel

MeEncoderOnBoard encoderLeft(SLOT2);
MeEncoderOnBoard encoderRight(SLOT1);
MeGyro gyro(0, 0x69);
MeRGBLed led(PORT0, LEDNUM);
MeUltrasonicSensor ultrason(PORT_10);
Adafruit_seesaw ss;

#pragma endregion

#pragma region Etats et variables globales

enum AppState {
  ATTENTE = 0,
  CALIBRATION = 10,
  DEMARRAGE = 20,
  RECHERCHE_LIGNE = 30,
  SUIVI_LIGNE = 40,
  VIRAGE = 50,
  APPROCHE_COLIS = 60,
  DEMI_TOUR = 70,
  ATTENTIF = 80,
  VERIFICATION = 90,
  STATIONNEMENT = 100,
  MANUEL = 110,
  TERMINE = 120
};

enum Phase {
  PHASE_VERS_BOITE,
  PHASE_VERS_T,
  PHASE_FIN
};

AppState appState = ATTENTE;
Phase phase = PHASE_VERS_BOITE;

unsigned long currentTime = 0;

int vitesseCroisiere = VITESSE_DEFAUT;
char dernierDeplacement = 'T';
char dernierMouvementRecu = 0;
char deplacementEnAttente = 0;
bool goApresCalibration = false;
String tamponSerie = "";
unsigned long dernierOctetRecu = 0;
int pwmG = 0;
int pwmD = 0;
int cibleG = 0;
int cibleD = 0;

struct Capteur {
  int valeurMin;
  int valeurMax;
  int valeurLue;
  int valeurNormalisee;
};

Capteur capteurs[NB_CAPTEURS];
int nbNoir = 0;
int nbNoirRecent = 0;
unsigned long dernierNoir[NB_CAPTEURS];
bool ligneVue = false;
long positionLigne = 0;
bool lineTrackerOk = false;

float pidIntegral = 0;
float pidLastError = 0;

long posDepartG = 0;
long posDepartD = 0;
long posAvanceG = 0;
long posAvanceD = 0;
bool pivotParGyro = true;

int distanceCm = 400;
int nbMesuresProches = 0;

bool chronoActif = false;
unsigned long chronoDebut = 0;
unsigned long chronoValeur = 0;

int dernierCheckpoint = 0;
int nbT = 0;
bool colisEnRoute = false;
bool colisDepose = false;
bool cpFFait = false;

bool cpAActif = false;
unsigned long cpADebut = 0;

bool arcEnCielActif = false;

unsigned long klaxonFin = 0;

bool commandeGo = false;
bool commandeStop = false;
bool commandeMan = false;
bool commandeCalibration = false;

unsigned long tempsCroisement = 0;

bool virageVersDroite = false;
int virageAngleMin = 45;
bool virageBalayage = false;
bool virageCoteDroit = false;
int etapeBalayage = 0;

#pragma endregion

#pragma region Encodeurs

void isr_process_encoderLeft(void) {
  if (digitalRead(encoderLeft.getPortB()) == 0) {
    encoderLeft.pulsePosMinus();
  } else {
    encoderLeft.pulsePosPlus();
  }
}

void isr_process_encoderRight(void) {
  if (digitalRead(encoderRight.getPortB()) == 0) {
    encoderRight.pulsePosMinus();
  } else {
    encoderRight.pulsePosPlus();
  }
}

void encoderConfig() {
  attachInterrupt(encoderLeft.getIntNum(), isr_process_encoderLeft, RISING);
  attachInterrupt(encoderRight.getIntNum(), isr_process_encoderRight, RISING);

  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);

  encoderLeft.setPulse(9);
  encoderRight.setPulse(9);
  encoderLeft.setRatio(39.267);
  encoderRight.setRatio(39.267);
  encoderLeft.setPosPid(1.8, 0, 1.2);
  encoderRight.setPosPid(1.8, 0, 1.2);
  encoderLeft.setSpeedPid(0.18, 0, 0);
  encoderRight.setSpeedPid(0.18, 0, 0);
}

#pragma endregion

#pragma region Moteurs

void moteurs(int g, int d) {
  cibleG = constrain(g, -255, 255);
  cibleD = constrain(d, -255, 255);
}

int rapprocher(int actuel, int cible) {
  if (cible == 0) return 0;
  if ((actuel > 0 && cible < 0) || (actuel < 0 && cible > 0)) return 0;
  if (abs(cible) <= abs(actuel)) return cible;
  int vitesse = abs(actuel);
  if (vitesse < PWM_DEPART) vitesse = PWM_DEPART;
  else vitesse += RAMPE_PWM;
  vitesse = min(vitesse, abs(cible));
  return cible > 0 ? vitesse : -vitesse;
}

void appliquerMoteurs() {
  encoderLeft.setTarPWM(pwmG);
  encoderRight.setTarPWM(-pwmD);
  encoderLeft.setMotorPwm(pwmG);
  encoderRight.setMotorPwm(-pwmD);
}

void arreter() { moteurs(0, 0); }
void avancer(int v) { moteurs(v, v); }
void reculer(int v) { moteurs(-v, -v); }
void pivoterGauche(int v) { moteurs(-v, v); }
void pivoterDroite(int v) { moteurs(v, -v); }

float anglePivot();

void pivoter(bool droite, int v) {
  if (droite) pivoterDroite(v);
  else pivoterGauche(v);
}

bool pivoterJusqua(bool droite, float cible) {
  float angle = anglePivot();
  if (angle >= cible - ANTICIPATION_ANGLE) {
    arreter();
    return true;
  }
  pivoter(droite, cible - angle <= ANGLE_RALENTIR ? VITESSE_PIVOT_FIN : VITESSE_PIVOT);
  return false;
}

void lancerVirage(bool droite, int angleMin) {
  virageVersDroite = droite;
  virageAngleMin = angleMin;
  virageBalayage = false;
}

void lancerBalayage(bool coteDroit) {
  virageVersDroite = coteDroit;
  virageCoteDroit = coteDroit;
  virageAngleMin = 0;
  virageBalayage = true;
}

float angleGyroCumule = 0;
float dernierAngleGyro = 0;

void demarrerAngleGyro() {
  angleGyroCumule = 0;
  dernierAngleGyro = gyro.getAngleZ();
}

float majAngleGyro() {
  float angle = gyro.getAngleZ();
  float delta = angle - dernierAngleGyro;
  if (delta > 180) delta -= 360;
  if (delta < -180) delta += 360;
  angleGyroCumule += delta;
  dernierAngleGyro = angle;
  return fabs(angleGyroCumule);
}

void demarrerPivot() {
  posDepartG = encoderLeft.getCurPos();
  posDepartD = encoderRight.getCurPos();
  demarrerAngleGyro();
}

float angleEncodeurs() {
  float degG = labs(encoderLeft.getCurPos() - posDepartG);
  float degD = labs(encoderRight.getCurPos() - posDepartD);
  float nbTours = ((degG + degD) / 2.0) / 360.0;
  float circRoue = PI * DIAMETRE_ROUE;
  float circRobot = PI * ENTRAXE;
  return nbTours * circRoue / circRobot * 360.0;
}

float anglePivot() {
  float angleGyro = majAngleGyro();
  float angleEnc = angleEncodeurs();
  bool gyroMuet = angleEnc >= 90 && angleGyro < GYRO_MIN_ATTENDU;
  bool gyroEnRetard = angleEnc > angleGyro * 1.5 + 45;
  pivotParGyro = !(gyroMuet || gyroEnRetard);
  return pivotParGyro ? angleGyro : angleEnc;
}

void demarrerAvance() {
  posAvanceG = encoderLeft.getCurPos();
  posAvanceD = encoderRight.getCurPos();
}

float distanceAvance() {
  float degG = labs(encoderLeft.getCurPos() - posAvanceG);
  float degD = labs(encoderRight.getCurPos() - posAvanceD);
  return ((degG + degD) / 2.0) / 360.0 * PI * DIAMETRE_ROUE;
}

void goStraight(int speed, bool firstRun) {
  static double zAngleGoal = 0;
  static double previousError = 0;
  const double kp = 3.0;
  const double kd = 1.0;

  if (firstRun) {
    zAngleGoal = gyro.getAngleZ();
    previousError = 0;
    moteurs(speed, speed);
    return;
  }

  double error = gyro.getAngleZ() - zAngleGoal;
  if (error > 180) error -= 360;
  if (error < -180) error += 360;
  double output = kp * error + kd * (error - previousError);
  previousError = error;
  moteurs(speed - output, speed + output);
}

#pragma endregion

#pragma region Capteur de ligne

int capteurLectureNormalisee(int index) {
  Capteur &c = capteurs[index];
  int etendue = c.valeurMax - c.valeurMin;
  if (etendue < ETENDUE_MIN) {
    return 1000;
  }
  float valeur = ((c.valeurLue - c.valeurMin) * 1.0) / etendue * 1000.0;
  return constrain((int)valeur, 0, 1000);
}

void normaliserValeurs() {
  for (int i = 0; i < NB_CAPTEURS; i++) {
    capteurs[i].valeurNormalisee = capteurLectureNormalisee(i);
  }
}

int noirceur(int index) {
  return 1000 - capteurs[index].valeurNormalisee;
}

void lireCapteurs() {
  for (int i = 0; i < NB_CAPTEURS; i++) {
    int canal = INVERSER_CAPTEURS ? (NB_CAPTEURS - 1 - i) : i;
    int v = ss.analogRead(canal);
    capteurs[i].valeurLue = v;
    if (v < capteurs[i].valeurMin) capteurs[i].valeurMin = v;
    if (v > capteurs[i].valeurMax) capteurs[i].valeurMax = v;
  }
}

void reinitialiserCalibration() {
  for (int i = 0; i < NB_CAPTEURS; i++) {
    capteurs[i].valeurMin = 1023;
    capteurs[i].valeurMax = 0;
  }
}

long calculerPositionLigne() {
  long somme = 0;
  long sommePonderee = 0;
  int maxNoirceur = 0;
  unsigned long maintenant = millis();
  nbNoir = 0;
  nbNoirRecent = 0;
  for (int i = 0; i < NB_CAPTEURS; i++) {
    int n = noirceur(i);
    if (n > maxNoirceur) maxNoirceur = n;
    if (n > SEUIL_NOIR) {
      nbNoir++;
      dernierNoir[i] = maintenant;
    }
    if (dernierNoir[i] != 0 && maintenant - dernierNoir[i] <= FENETRE_T_MS) nbNoirRecent++;
    int poids = n - BRUIT_CAPTEUR;
    if (poids < 0) poids = 0;
    somme += poids;
    sommePonderee += (long)poids * (i - 2);
  }
  ligneVue = maxNoirceur >= SEUIL_VUE && somme > 0;
  if (ligneVue) {
    positionLigne = 1000L * sommePonderee / somme;
  }
  return positionLigne;
}

float computePID(float position, float consigne) {
  float error = position - consigne;
  pidIntegral += error;
  pidIntegral = constrain(pidIntegral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  float derivative = error - pidLastError;
  pidLastError = error;
  return KP * error + KI * pidIntegral + KD * derivative;
}

void reinitialiserPID() {
  pidIntegral = 0;
  pidLastError = 0;
  positionLigne = 0;
}

void suivreLigne(float adjustment, int vitesse) {
  int gauche = constrain((int)(vitesse + adjustment), 0, 255);
  int droite = constrain((int)(vitesse - adjustment), 0, 255);
  moteurs(gauche, droite);
}

#pragma endregion

#pragma region Affichage DEL

void eteindreAnneau() {
  led.setColor(0, 0, 0, 0);
  led.show();
}

void anneauCouleur(int r, int g, int b) {
  led.setColor(0, r, g, b);
  led.show();
}

void roueCouleur(byte pos, int &r, int &g, int &b) {
  pos = 255 - pos;
  if (pos < 85) {
    r = 255 - pos * 3; g = 0; b = pos * 3;
  } else if (pos < 170) {
    pos -= 85;
    r = 0; g = pos * 3; b = 255 - pos * 3;
  } else {
    pos -= 170;
    r = pos * 3; g = 255 - pos * 3; b = 0;
  }
}

void arcEnCiel(unsigned long ct) {
  static unsigned long lastTime = 0;
  static byte decalage = 0;
  const int rate = 40;
  if (ct - lastTime < rate) return;
  lastTime = ct;
  for (int i = 0; i < LEDNUM; i++) {
    int r, g, b;
    roueCouleur((byte)(i * 256 / LEDNUM + decalage), r, g, b);
    led.setColor(i + 1, r / 4, g / 4, b / 4);
  }
  led.show();
  decalage += 4;
}

void afficherProgression() {
  led.setColor(0, 0, 0, 0);
  if (colisDepose) {
    for (int i = 0; i < 6; i++) led.setColor(LEDS_DEVANT[i], 0, 150, 0);
  } else if (colisEnRoute) {
    for (int i = 0; i < 6; i++) led.setColor(LEDS_DEVANT[i], 255, 80, 0);
  }

  int n = (colisEnRoute || colisDepose) ? min(dernierCheckpoint, 6) : 0;
  for (int i = 0; i < n; i++) led.setColor(LEDS_DERRIERE[i], 50, 0, 50);

  if (cpAActif) {
    led.setColor(2, 255, 0, 0);
    led.setColor(9, 255, 0, 0);
  }
  led.show();
}

#pragma endregion

#pragma region Telemetrie

unsigned long valeurChrono() {
  if (chronoActif) return millis() - chronoDebut;
  return chronoValeur;
}

void envoyerJson(bool complet, int valeurEtat, int checkpoint) {
  StaticJsonDocument<256> doc;
  doc["ts"] = millis();
  doc["chrono"] = valeurChrono();
  if (complet) {
    doc["gz"] = gyro.getGyroZ();
    JsonObject pwm = doc.createNestedObject("pwm");
    pwm["l"] = pwmG;
    pwm["r"] = pwmD;
    JsonArray capt = doc.createNestedArray("capt");
    for (int i = 0; i < NB_CAPTEURS; i++) capt.add(capteurs[i].valeurNormalisee);
    doc["etat"] = (int)appState / 10;
  }
  if (valeurEtat >= 0) doc["etat"] = valeurEtat / 10;
  if (checkpoint > 0) doc["cp"] = checkpoint;
  serializeJson(doc, Serial);
  Serial.println();
}

void checkpoint(int numero) {
  dernierCheckpoint = numero;
  envoyerJson(false, -1, numero);
  afficherProgression();
}

#pragma endregion

#pragma region Taches

void gyroTask(unsigned long ct) {
  gyro.update();
}

void lineTask(unsigned long ct) {
  static unsigned long lastTime = 0;
  const int rate = 5;
  if (!lineTrackerOk) return;
  if (ct - lastTime < rate) return;
  lastTime = ct;
  lireCapteurs();
  normaliserValeurs();
  calculerPositionLigne();
}

void distanceTask(unsigned long ct) {
  static unsigned long lastTime = 0;
  const int rate = 60;
  if (ct - lastTime < rate) return;
  lastTime = ct;
  int d = (int)ultrason.distanceCm();
  if (d <= 0) d = 400;
  distanceCm = d;
  if (d <= DIST_CP_F) nbMesuresProches++;
  else nbMesuresProches = 0;
}

void telemetryTask(unsigned long ct) {
  static unsigned long lastTime = 0;
  const int rate = 1000;
  if (ct - lastTime < rate) return;
  lastTime = ct;
  envoyerJson(true, -1, 0);
}

void moteurTask(unsigned long ct) {
  static unsigned long lastTime = 0;
  const int rate = 5;
  if (ct - lastTime >= rate) {
    lastTime = ct;
    pwmG = rapprocher(pwmG, cibleG);
    pwmD = rapprocher(pwmD, cibleD);
    appliquerMoteurs();
  }
  encoderLeft.loop();
  encoderRight.loop();
}

void klaxonTask(unsigned long ct) {
  if (klaxonFin != 0 && (long)(ct - klaxonFin) >= 0) {
    analogWrite(BUZZER_PIN, 0);
    klaxonFin = 0;
  }
}

void ledTask(unsigned long ct) {
  if (arcEnCielActif) arcEnCiel(ct);
  if (cpAActif && ct - cpADebut >= DUREE_CP_A_MS) {
    cpAActif = false;
    afficherProgression();
  }
}

void klaxon() {
  analogWrite(BUZZER_PIN, 127);
  klaxonFin = millis() + DUREE_KLAXON_MS;
}

#pragma endregion

#pragma region Commandes

void accuser(const String &cmd) {
  Serial.print("j'ai execute ");
  Serial.println(cmd);
}

void commandeDeplacement(char c) {
  if (appState != MANUEL) return;
  dernierDeplacement = c;
  switch (c) {
    case 'W': avancer(vitesseCroisiere); break;
    case 'S': reculer(vitesseCroisiere); break;
    case 'A': pivoterGauche(vitesseCroisiere); break;
    case 'D': pivoterDroite(vitesseCroisiere); break;
    case 'T': arreter(); break;
  }
}

int separer(const String &s, int valeurs[], int maxValeurs) {
  int n = 0;
  int debut = s.indexOf(',') + 1;
  while (debut > 0 && n < maxValeurs) {
    int fin = s.indexOf(',', debut);
    String morceau = (fin < 0) ? s.substring(debut) : s.substring(debut, fin);
    morceau.trim();
    valeurs[n++] = morceau.toInt();
    if (fin < 0) break;
    debut = fin + 1;
  }
  return n;
}

void commandeLumiere(const String &cmd) {
  int v[4];
  int n = separer(cmd, v, 4);
  if (n == 3) {
    led.setColor(0, constrain(v[0], 0, 255), constrain(v[1], 0, 255), constrain(v[2], 0, 255));
    led.show();
  } else if (n == 4 && v[0] >= 1 && v[0] <= LEDNUM) {
    led.setColor(v[0], constrain(v[1], 0, 255), constrain(v[2], 0, 255), constrain(v[3], 0, 255));
    led.show();
  }
}

void commandeVitesse(const String &cmd) {
  int v[1];
  if (separer(cmd, v, 1) == 1) {
    vitesseCroisiere = constrain(v[0], 50, 255);
    if (appState == MANUEL && dernierDeplacement != 'T') commandeDeplacement(dernierDeplacement);
  }
}

String normaliserCommande(String cmd) {
  cmd.trim();
  while (cmd.startsWith("!")) cmd.remove(0, 1);
  cmd.trim();
  cmd.toUpperCase();
  if (cmd == "G" || cmd == "START" || cmd == "DEPART") return "GO";
  if (cmd == "X" || cmd == "ARRET") return "STOP";
  if (cmd == "M" || cmd == "MANUEL") return "MAN";
  if (cmd == "CAL" || cmd == "CALIBRATION") return "C";
  if (cmd == "ESPACE" || cmd == "SPACE") return "T";
  return cmd;
}

bool missionEnCours() {
  return appState != ATTENTE && appState != CALIBRATION && appState != MANUEL && appState != TERMINE;
}

void traiterCommande(String cmd) {
  String original = cmd;
  original.trim();
  cmd = normaliserCommande(cmd);
  if (cmd.length() == 0) return;

  if (cmd.length() == 1 && String("WASDTE").indexOf(cmd.charAt(0)) >= 0) {
    char c = cmd.charAt(0);
    bool nouveau = c != dernierMouvementRecu;
    dernierMouvementRecu = c;
    if (c == 'E') {
      klaxon();
    } else if (appState == MANUEL) {
      commandeDeplacement(c);
    } else if (c != 'T' && (appState == ATTENTE || appState == TERMINE)) {
      deplacementEnAttente = c;
      commandeMan = true;
    } else if (c != 'T' && nouveau) {
      Serial.println("Deplacement ignore : appuyer sur M pour le mode manuel");
      return;
    }
    if (nouveau) accuser(cmd);
    return;
  }
  dernierMouvementRecu = 0;

  if (cmd == "GO") {
    if (missionEnCours()) {
      Serial.println("GO ignore : mission deja en cours (X pour arreter)");
      return;
    }
    if (appState == CALIBRATION) {
      goApresCalibration = true;
      Serial.println("GO recu : depart apres la calibration");
      return;
    }
    commandeGo = true;
  }
  else if (cmd == "STOP") commandeStop = true;
  else if (cmd == "MAN") commandeMan = true;
  else if (cmd == "C") {
    if (missionEnCours()) {
      Serial.println("Calibration ignoree : mission en cours (X pour arreter)");
      return;
    }
    commandeCalibration = true;
  }
  else if (cmd.startsWith("L,")) commandeLumiere(cmd);
  else if (cmd.startsWith("P,")) commandeVitesse(cmd);
  else {
    Serial.print("Commande inconnue : ");
    Serial.println(cmd);
    return;
  }
  if (cmd.startsWith("P,") || cmd.startsWith("L,")) accuser(original);
  else accuser(cmd);
}

void traiterTampon() {
  String message = tamponSerie;
  tamponSerie = "";
  if (message.length() > 2 && (byte)message.charAt(0) == 0xFF && (byte)message.charAt(1) == 0x55) {
    int n = message.length();
    byte crc = 0;
    for (int i = 0; i < n - 1; i++) crc ^= (byte)message.charAt(i);
    if (crc == (byte)message.charAt(n - 1)) message.remove(n - 1);
    message.remove(0, 2);
  }
  traiterCommande(message);
}

void serialEvent() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    dernierOctetRecu = millis();
    if (c == '\n' || c == '\r') {
      if (tamponSerie.length() > 0) traiterTampon();
    } else if (tamponSerie.length() < 64) {
      tamponSerie += c;
    }
  }
}

void receptionTask(unsigned long ct) {
  if (tamponSerie.length() > 0 && ct - dernierOctetRecu >= 40) traiterTampon();
}

#pragma endregion

#pragma region Etats

void changerEtat(AppState prochain) {
  arreter();
  commandeGo = false;
  commandeStop = false;
  commandeMan = false;
  commandeCalibration = false;
  appState = prochain;
}

bool commandeGlobale(AppState &prochainEtat) {
  bool exiting = false;
  if (commandeMan && appState != MANUEL && appState != TERMINE) {
    commandeMan = false;
    prochainEtat = MANUEL;
    exiting = true;
  }
  if (commandeStop && appState != TERMINE) {
    commandeStop = false;
    goApresCalibration = false;
    deplacementEnAttente = 0;
    prochainEtat = TERMINE;
    exiting = true;
  }
  return exiting;
}

void entreeEtat(AppState e) {
  envoyerJson(false, (int)e, 0);
}

void attenteState(unsigned long ct) {
  static bool firstTime = true;
  if (firstTime) {
    firstTime = false;
    arreter();
    entreeEtat(ATTENTE);
    if (goApresCalibration) {
      goApresCalibration = false;
      commandeGo = true;
    }
    return;
  }

  bool exiting = false;
  AppState prochainEtat = ATTENTE;

  bool transitionCalibration = commandeCalibration;
  if (transitionCalibration) {
    commandeCalibration = false;
    prochainEtat = CALIBRATION;
    exiting = true;
  }
  bool transitionGo = commandeGo;
  if (transitionGo) {
    commandeGo = false;
    prochainEtat = DEMARRAGE;
    exiting = true;
  }
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (exiting) {
    firstTime = true;
    changerEtat(prochainEtat);
  }
}

void calibrationState(unsigned long ct) {
  static bool firstTime = true;
  static unsigned long tempsArret = 0;
  if (firstTime) {
    firstTime = false;
    entreeEtat(CALIBRATION);
    reinitialiserCalibration();
    tempsArret = 0;
    demarrerPivot();
    pivoterDroite(VITESSE_PIVOT);
    return;
  }

  if (tempsArret == 0 && (pivoterJusqua(true, ANGLE_CALIBRATION) || angleEncodeurs() >= 2 * ANGLE_CALIBRATION)) {
    arreter();
    tempsArret = ct;
  }
  float angle = anglePivot();

  bool exiting = false;
  AppState prochainEtat = CALIBRATION;

  bool transitionFini = tempsArret != 0 && ct - tempsArret >= DELAI_MESURE_MS;
  if (transitionFini) {
    prochainEtat = ATTENTE;
    exiting = true;
  }
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (exiting) {
    for (int i = 0; i < NB_CAPTEURS; i++) {
      if (capteurs[i].valeurMax - capteurs[i].valeurMin < ETENDUE_MIN) {
        capteurs[i].valeurMin = 1023;
        capteurs[i].valeurMax = 0;
      }
    }
    Serial.print("Calibration terminee (");
    Serial.print(pivotParGyro ? "gyroscope " : "encodeurs ");
    Serial.print(angle);
    Serial.println(" deg)");
    firstTime = true;
    changerEtat(prochainEtat);
  }
}

void demarrageState(unsigned long ct) {
  static bool firstTime = true;
  static unsigned long tempsEntree = 0;
  static int etape = 0;
  if (firstTime) {
    firstTime = false;
    entreeEtat(DEMARRAGE);
    if (capteurs[2].valeurMax - capteurs[2].valeurMin < ETENDUE_MIN) Serial.println("Attention : calibration requise (commande C)");
    tempsEntree = ct;
    etape = 0;
    arcEnCielActif = true;
    return;
  }

  unsigned long t = ct - tempsEntree;
  if (etape == 0 && t >= 3000) {
    arcEnCielActif = false;
    anneauCouleur(255, 0, 0);
    Serial.println("3");
    etape = 1;
  } else if (etape == 1 && t >= 4000) {
    anneauCouleur(255, 180, 0);
    Serial.println("2");
    etape = 2;
  } else if (etape == 2 && t >= 5000) {
    anneauCouleur(0, 255, 0);
    Serial.println("1");
    etape = 3;
  }

  bool exiting = false;
  AppState prochainEtat = DEMARRAGE;

  bool transitionDepart = etape == 3 && t >= 6000;
  if (transitionDepart) {
    eteindreAnneau();
    Serial.println("GO!Boy");
    chronoDebut = millis();
    chronoActif = true;
    dernierCheckpoint = 0;
    nbT = 0;
    colisEnRoute = false;
    colisDepose = false;
    cpFFait = false;
    phase = PHASE_VERS_BOITE;
    reinitialiserPID();
    prochainEtat = ligneVue ? SUIVI_LIGNE : RECHERCHE_LIGNE;
    exiting = true;
  }
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (exiting) {
    arcEnCielActif = false;
    firstTime = true;
    changerEtat(prochainEtat);
  }
}

void rechercheLigneState(unsigned long ct) {
  static bool firstTime = true;
  static unsigned long tempsLigne = 0;
  static unsigned long lastTime = 0;
  const int rate = 10;
  if (firstTime) {
    firstTime = false;
    entreeEtat(RECHERCHE_LIGNE);
    tempsLigne = 0;
    goStraight(vitesseCroisiere, true);
    return;
  }

  if (tempsLigne == 0 && nbNoir >= 2) {
    tempsLigne = ct;
    demarrerAvance();
  }

  bool exiting = false;
  AppState prochainEtat = RECHERCHE_LIGNE;

  bool transitionLigne = tempsLigne != 0 && distanceAvance() >= DISTANCE_CENTRAGE_MM;
  if (transitionLigne) {
    lancerVirage(PREMIER_VIRAGE_DROITE, 45);
    prochainEtat = VIRAGE;
    exiting = true;
  }
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (exiting) {
    firstTime = true;
    changerEtat(prochainEtat);
    return;
  }

  if (ct - lastTime < rate) return;
  lastTime = ct;
  goStraight(vitesseCroisiere, false);
}

void virageState(unsigned long ct) {
  static bool firstTime = true;
  if (firstTime) {
    firstTime = false;
    entreeEtat(VIRAGE);
    etapeBalayage = 0;
    demarrerPivot();
    pivoter(virageVersDroite, VITESSE_PIVOT);
    return;
  }

  bool exiting = false;
  AppState prochainEtat = VIRAGE;

  if (virageBalayage && etapeBalayage == 0 && anglePivot() >= ANGLE_BALAYAGE) {
    etapeBalayage = 1;
    demarrerPivot();
    pivoter(!virageCoteDroit, VITESSE_PIVOT);
  } else if (virageBalayage && etapeBalayage == 1 && anglePivot() >= 2 * ANGLE_BALAYAGE) {
    virageBalayage = false;
  }

  bool centreSurLigne = noirceur(1) > SEUIL_NOIR || noirceur(2) > SEUIL_NOIR || noirceur(3) > SEUIL_NOIR;
  bool transitionAligne = anglePivot() >= virageAngleMin && centreSurLigne;
  if (transitionAligne) {
    reinitialiserPID();
    prochainEtat = SUIVI_LIGNE;
    exiting = true;
  }
  bool transitionEchec = anglePivot() >= 360;
  if (transitionEchec) {
    Serial.println("Ligne introuvable");
    prochainEtat = ATTENTE;
    exiting = true;
  }
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (exiting) {
    firstTime = true;
    changerEtat(prochainEtat);
  }
}

void suiviLigneState(unsigned long ct) {
  static bool firstTime = true;
  static unsigned long lastTime = 0;
  static unsigned long debutPerte = 0;
  static unsigned long tempsEntree = 0;
  static unsigned long dernierPivot = 0;
  const int rate = 10;
  if (firstTime) {
    firstTime = false;
    entreeEtat(SUIVI_LIGNE);
    debutPerte = 0;
    tempsEntree = ct;
    dernierPivot = ct;
    return;
  }
  bool objetsActifs = ct - tempsEntree >= DELAI_IGNORER_OBJET_MS;

  bool exiting = false;
  AppState prochainEtat = SUIVI_LIGNE;
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (!exiting) {
    bool transitionBoite = objetsActifs && phase == PHASE_VERS_BOITE && distanceCm <= DIST_BOITE_CP_A;
    if (transitionBoite) {
      cpAActif = true;
      cpADebut = ct;
      checkpoint(1);
      prochainEtat = APPROCHE_COLIS;
      exiting = true;
    }

    bool transitionSignal = objetsActifs && phase == PHASE_VERS_T && distanceCm <= DIST_SIGNALISATION;
    if (transitionSignal) {
      prochainEtat = ATTENTIF;
      exiting = true;
    }

    bool sansPivotRecent = ct - dernierPivot > 2 * FENETRE_T_MS;
    bool transitionCroisement = objetsActifs && sansPivotRecent && nbNoirRecent >= NB_CAPTEURS_T;
    if (transitionCroisement) {
      tempsCroisement = ct;
      prochainEtat = ATTENTIF;
      exiting = true;
    }

    if (!ligneVue) {
      if (debutPerte == 0) debutPerte = ct;
    } else {
      debutPerte = 0;
    }
    bool transitionAngleDroit = !exiting && debutPerte != 0 && ct - debutPerte >= DELAI_PERTE_MS;
    if (transitionAngleDroit) {
      lancerVirage(positionLigne > 0, 0);
      prochainEtat = VIRAGE;
      exiting = true;
    }
  }

  if (exiting) {
    firstTime = true;
    changerEtat(prochainEtat);
    return;
  }

  if (ct - lastTime < rate) return;
  lastTime = ct;
  if (!ligneVue) {
    if (debutPerte != 0 && ct - debutPerte >= DELAI_PIVOT_PERTE_MS) {
      pivoter(positionLigne > 0, VITESSE_PIVOT);
      dernierPivot = ct;
    }
    return;
  }
  suivreLigne(computePID(positionLigne, 0), vitesseCroisiere);
}

void approcheColisState(unsigned long ct) {
  static bool firstTime = true;
  static bool enLigneDroite = false;
  static unsigned long lastTime = 0;
  const int rate = 10;
  if (firstTime) {
    firstTime = false;
    entreeEtat(APPROCHE_COLIS);
    enLigneDroite = false;
    return;
  }

  bool exiting = false;
  AppState prochainEtat = APPROCHE_COLIS;

  bool transitionColis = distanceCm <= DIST_BOITE_COLIS;
  if (transitionColis) {
    arreter();
    colisEnRoute = true;
    checkpoint(2);
    phase = PHASE_VERS_T;
    prochainEtat = DEMI_TOUR;
    exiting = true;
  }
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (exiting) {
    firstTime = true;
    changerEtat(prochainEtat);
    return;
  }

  if (ct - lastTime < rate) return;
  lastTime = ct;
  if (ligneVue && !enLigneDroite) {
    suivreLigne(computePID(positionLigne, 0), VITESSE_LENTE);
  } else {
    goStraight(VITESSE_LENTE, !enLigneDroite);
    enLigneDroite = true;
  }
}

void demiTourState(unsigned long ct) {
  static bool firstTime = true;
  static bool pivotFini = false;
  static unsigned long lastTime = 0;
  const int rate = 10;
  if (firstTime) {
    firstTime = false;
    entreeEtat(DEMI_TOUR);
    pivotFini = false;
    demarrerPivot();
    pivoterGauche(VITESSE_PIVOT);
    return;
  }

  if (!pivotFini && pivoterJusqua(false, 180)) {
    pivotFini = true;
    if (!ligneVue) goStraight(VITESSE_LENTE, true);
  }

  bool exiting = false;
  AppState prochainEtat = DEMI_TOUR;

  bool transitionLigne = pivotFini && ligneVue;
  if (transitionLigne) {
    reinitialiserPID();
    prochainEtat = SUIVI_LIGNE;
    exiting = true;
  }
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (exiting) {
    firstTime = true;
    changerEtat(prochainEtat);
    return;
  }

  if (!pivotFini) return;
  if (ct - lastTime < rate) return;
  lastTime = ct;
  goStraight(VITESSE_LENTE, false);
}

void attentifState(unsigned long ct) {
  static bool firstTime = true;
  static unsigned long tempsT = 0;
  static unsigned long tempsEntreeAttentif = 0;
  static unsigned long debutPerte = 0;
  static unsigned long lastTime = 0;
  const int rate = 10;
  if (firstTime) {
    firstTime = false;
    entreeEtat(ATTENTIF);
    tempsEntreeAttentif = ct;
    tempsT = tempsCroisement;
    tempsCroisement = 0;
    debutPerte = 0;
    if (tempsT != 0) {
      demarrerAvance();
      goStraight(VITESSE_LENTE, true);
    }
    return;
  }

  bool extremitesNoires = dernierNoir[0] > tempsEntreeAttentif && dernierNoir[NB_CAPTEURS - 1] > tempsEntreeAttentif
                          && ct - dernierNoir[0] <= FENETRE_T_ATTENTIF_MS && ct - dernierNoir[NB_CAPTEURS - 1] <= FENETRE_T_ATTENTIF_MS;
  if (tempsT == 0 && (nbNoirRecent >= NB_CAPTEURS_T || extremitesNoires)) {
    tempsT = ct;
    demarrerAvance();
    goStraight(VITESSE_LENTE, true);
  }
  if (tempsT == 0) {
    if (ligneVue) debutPerte = 0;
    else if (debutPerte == 0) debutPerte = ct;
  }

  bool exiting = false;
  AppState prochainEtat = ATTENTIF;

  bool transitionT = tempsT != 0 && distanceAvance() >= DISTANCE_CENTRAGE_MM;
  if (transitionT) {
    prochainEtat = VERIFICATION;
    exiting = true;
  }
  bool transitionFinLigne = tempsT == 0 && debutPerte != 0 && ct - debutPerte >= 100;
  if (transitionFinLigne) {
    prochainEtat = DEMI_TOUR;
    exiting = true;
  }
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (exiting) {
    firstTime = true;
    changerEtat(prochainEtat);
    return;
  }

  if (ct - lastTime < rate) return;
  lastTime = ct;
  if (tempsT != 0) goStraight(VITESSE_LENTE, false);
  else if (ligneVue) suivreLigne(computePID(positionLigne, 0), VITESSE_LENTE);
}

void verificationState(unsigned long ct) {
  static bool firstTime = true;
  static int etape = 0;
  static unsigned long tempsArret = 0;
  static bool libreADroite = true;
  if (firstTime) {
    firstTime = false;
    entreeEtat(VERIFICATION);
    etape = 0;
    demarrerPivot();
    pivoterDroite(VITESSE_PIVOT);
    return;
  }

  bool exiting = false;
  AppState prochainEtat = VERIFICATION;

  if (etape == 0 && pivoterJusqua(true, 90)) {
    tempsArret = ct;
    etape = 1;
  } else if (etape == 1 && ct - tempsArret >= DELAI_MESURE_MS) {
    if (distanceCm > DIST_BLOQUE) {
      libreADroite = true;
      etape = 10;
    } else {
      demarrerPivot();
      pivoterGauche(VITESSE_PIVOT);
      etape = 2;
    }
  } else if (etape == 2 && pivoterJusqua(false, 180)) {
    tempsArret = ct;
    etape = 3;
  } else if (etape == 3 && ct - tempsArret >= DELAI_MESURE_MS) {
    if (distanceCm > DIST_BLOQUE) {
      libreADroite = false;
      etape = 10;
    } else {
      demarrerPivot();
      pivoterDroite(VITESSE_PIVOT);
      etape = 4;
    }
  } else if (etape == 4 && pivoterJusqua(true, 90)) {
    etape = 20;
  }

  bool transitionLibre = etape == 10;
  if (transitionLibre) {
    checkpoint(3 + nbT);
    nbT++;
    lancerBalayage(libreADroite);
    prochainEtat = VIRAGE;
    exiting = true;
  }
  bool transitionSansIssue = etape == 20;
  if (transitionSansIssue) {
    phase = PHASE_FIN;
    prochainEtat = STATIONNEMENT;
    exiting = true;
  }
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (exiting) {
    firstTime = true;
    changerEtat(prochainEtat);
  }
}

void stationnementState(unsigned long ct) {
  static bool firstTime = true;
  static unsigned long tempsEntree = 0;
  static unsigned long lastTime = 0;
  const int rate = 10;
  if (firstTime) {
    firstTime = false;
    entreeEtat(STATIONNEMENT);
    tempsEntree = ct;
    goStraight(VITESSE_LENTE, true);
    return;
  }

  bool exiting = false;
  AppState prochainEtat = STATIONNEMENT;

  bool transitionStationne = distanceCm <= DIST_STATIONNEMENT || ct - tempsEntree >= TIMEOUT_STATIONNEMENT_MS;
  if (transitionStationne) {
    arreter();
    colisEnRoute = false;
    colisDepose = true;
    checkpoint(5);
    prochainEtat = MANUEL;
    exiting = true;
  }
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (exiting) {
    firstTime = true;
    changerEtat(prochainEtat);
    return;
  }

  if (ct - lastTime < rate) return;
  lastTime = ct;
  goStraight(VITESSE_LENTE, false);
}

void manuelState(unsigned long ct) {
  static bool firstTime = true;
  if (firstTime) {
    firstTime = false;
    arreter();
    dernierDeplacement = 'T';
    entreeEtat(MANUEL);
    if (deplacementEnAttente != 0) {
      commandeDeplacement(deplacementEnAttente);
      deplacementEnAttente = 0;
    }
    return;
  }

  if (colisDepose && !cpFFait && !commandeStop && nbMesuresProches >= NB_MESURES_CP_F) {
    cpFFait = true;
    arreter();
    checkpoint(6);
  }

  commandeMan = false;

  bool exiting = false;
  AppState prochainEtat = MANUEL;

  bool transitionCalibration = commandeCalibration;
  if (transitionCalibration) {
    commandeCalibration = false;
    prochainEtat = CALIBRATION;
    exiting = true;
  }
  bool transitionGo = commandeGo;
  if (transitionGo) {
    commandeGo = false;
    prochainEtat = DEMARRAGE;
    exiting = true;
  }
  if (commandeGlobale(prochainEtat)) exiting = true;

  if (exiting) {
    firstTime = true;
    changerEtat(prochainEtat);
  }
}

void termineState(unsigned long ct) {
  static bool firstTime = true;
  if (firstTime) {
    firstTime = false;
    arreter();
    if (chronoActif) {
      chronoValeur = millis() - chronoDebut;
      chronoActif = false;
    }
    entreeEtat(TERMINE);
    arcEnCielActif = true;
    return;
  }

  bool exiting = false;
  AppState prochainEtat = TERMINE;

  bool transitionRelance = commandeGo;
  if (transitionRelance) {
    commandeGo = false;
    prochainEtat = DEMARRAGE;
    exiting = true;
  }
  bool transitionManuel = commandeMan;
  if (transitionManuel) {
    commandeMan = false;
    prochainEtat = MANUEL;
    exiting = true;
  }
  bool transitionCalibration = commandeCalibration;
  if (transitionCalibration) {
    commandeCalibration = false;
    prochainEtat = CALIBRATION;
    exiting = true;
  }
  commandeStop = false;

  if (exiting) {
    arcEnCielActif = false;
    eteindreAnneau();
    firstTime = true;
    changerEtat(prochainEtat);
  }
}

void stateManager(unsigned long ct) {
  switch (appState) {
    case ATTENTE: attenteState(ct); break;
    case CALIBRATION: calibrationState(ct); break;
    case DEMARRAGE: demarrageState(ct); break;
    case RECHERCHE_LIGNE: rechercheLigneState(ct); break;
    case SUIVI_LIGNE: suiviLigneState(ct); break;
    case VIRAGE: virageState(ct); break;
    case APPROCHE_COLIS: approcheColisState(ct); break;
    case DEMI_TOUR: demiTourState(ct); break;
    case ATTENTIF: attentifState(ct); break;
    case VERIFICATION: verificationState(ct); break;
    case STATIONNEMENT: stationnementState(ct); break;
    case MANUEL: manuelState(ct); break;
    case TERMINE: termineState(ct); break;
  }
}

#pragma endregion

#pragma region setup-loop

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);

  encoderConfig();

  pinMode(BUZZER_PIN, OUTPUT);
  led.setpin(LED_PIN);
  eteindreAnneau();

  gyro.begin();

  reinitialiserCalibration();
  lineTrackerOk = ss.begin();
  if (!lineTrackerOk) Serial.println("Erreur : capteur de ligne introuvable");

  arreter();
  lancerVirage(PREMIER_VIRAGE_DROITE, 45);
  Serial.println("Robot pret");
}

void loop() {
  currentTime = millis();

  gyroTask(currentTime);
  lineTask(currentTime);
  distanceTask(currentTime);
  klaxonTask(currentTime);
  ledTask(currentTime);
  telemetryTask(currentTime);
  receptionTask(currentTime);

  stateManager(currentTime);
  moteurTask(currentTime);
}

#pragma endregion