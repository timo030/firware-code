// ============================================================
//  FIRMWARE - Systeme d'alerte intrusion        version 2.0
//  Carte   : ESP32 DevKit
//  Capteurs: PIR HC-SR501 (presence) + module son (bruit)
//  Sorties : LED (GPIO 25), buzzer actif via transistor (GPIO 33)
//
//  Logique :
//    NORMAL     : aucune detection recente
//    PREALERTE  : PIR seul OU son seul        -> LED lente
//    ALARME     : PIR ET son dans la fenetre  -> LED rapide + buzzer
//
//  Commandes via le moniteur serie (115200 bauds) :
//    s = statut      r = reinitialiser      m = muet on/off
//    h = aide
// ============================================================
#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif
#define FW_VERSION "2.0"

// ---------------- Broches ----------------
const byte PIN_PIR    = 27;
const byte PIN_SON_DO = 26;
const byte PIN_SON_AO = 34;   // optionnelle (entree seule, ADC1)
const byte PIN_LED    = 25;
const byte PIN_BUZZER = 33;

// ---------------- Reglages ----------------
// Niveau de DO quand un bruit depasse le seuil (depend du module).
// Si aucun bruit n'est detecte (ou detection permanente), inverser.
const int  SON_NIVEAU_ACTIF = LOW;

const bool UTILISER_AO = false;   // lecture analogique en complement
const int  SEUIL_AO    = 2500;    // 0 a 4095

const unsigned long DUREE_CHAUFFE_PIR   = 60000;  // ms
const unsigned long FENETRE_CORRELATION = 5000;   // ms
const unsigned long DUREE_ALARME_MIN    = 10000;  // ms
const unsigned long CLIGNOT_PREALERTE   = 600;    // ms
const unsigned long CLIGNOT_ALARME      = 150;    // ms
const unsigned long ANTI_SPAM_LOG       = 300;    // ms entre deux messages

// ---------------- Etats ----------------
const byte ETAT_NORMAL    = 0;
const byte ETAT_PREALERTE = 1;
const byte ETAT_ALARME    = 2;

byte etat = ETAT_NORMAL;
unsigned long debutEtat = 0;

// ---------------- Donnees capteurs ----------------
// Variables ecrites dans les interruptions : volatile
volatile unsigned long isrTPir = 0;
volatile unsigned long isrTSon = 0;
volatile unsigned long isrNbPir = 0;
volatile unsigned long isrNbSon = 0;

unsigned long tPir = 0;   // derniere presence (0 = jamais)
unsigned long tSon = 0;   // dernier bruit     (0 = jamais)

unsigned long nbPirVu = 0;
unsigned long nbSonVu = 0;
unsigned long dernierLogPir = 0;
unsigned long dernierLogSon = 0;

// ---------------- Sorties / statistiques ----------------
unsigned long dernierClignot = 0;
bool etatClignot = false;
bool muet = false;

unsigned long totalPrealertes = 0;
unsigned long totalAlarmes = 0;

// ============================================================
//  Interruptions (courtes : on note seulement l'heure)
// ============================================================
void IRAM_ATTR isrPir() {
  isrTPir = millis();
  isrNbPir++;
}

void IRAM_ATTR isrSon() {
  isrTSon = millis();
  isrNbSon++;
}

// ============================================================
//  Utilitaires
// ============================================================
bool recent(unsigned long t, unsigned long maintenant, unsigned long fenetre) {
  return (t != 0) && (maintenant - t <= fenetre);
}

const char* nomEtat(byte e) {
  if (e == ETAT_NORMAL)    return "NORMAL";
  if (e == ETAT_PREALERTE) return "PREALERTE";
  return "ALARME";
}

// ============================================================
//  Lecture des capteurs
// ============================================================
void lirePir(unsigned long maintenant) {
  if (maintenant < DUREE_CHAUFFE_PIR) return;   // chauffe : on ignore

  // Le PIR reste a HIGH pendant sa temporisation : on rafraichit tant que HIGH
  if (digitalRead(PIN_PIR) == HIGH) tPir = maintenant;

  // Front montant capte par l'interruption
  unsigned long t = isrTPir;
  if (t >= DUREE_CHAUFFE_PIR && t > tPir) tPir = t;

  unsigned long nb = isrNbPir;
  if (nb != nbPirVu && maintenant - dernierLogPir > ANTI_SPAM_LOG) {
    Serial.println("[PIR] presence detectee");
    dernierLogPir = maintenant;
  }
  nbPirVu = nb;
}

void lireSon(unsigned long maintenant) {
  // Bruit bref capte par l'interruption
  unsigned long t = isrTSon;
  if (t != 0 && t > tSon) tSon = t;

  // Niveau actuel de DO (bruit prolonge)
  if (digitalRead(PIN_SON_DO) == SON_NIVEAU_ACTIF) tSon = maintenant;

  // Entree analogique en complement
  if (UTILISER_AO && analogRead(PIN_SON_AO) > SEUIL_AO) tSon = maintenant;

  unsigned long nb = isrNbSon;
  if (nb != nbSonVu && maintenant - dernierLogSon > ANTI_SPAM_LOG) {
    Serial.println("[SON] bruit detecte");
    dernierLogSon = maintenant;
  }
  nbSonVu = nb;
}

// ============================================================
//  Machine d'etats
// ============================================================
void changerEtat(byte nouvelEtat, unsigned long maintenant) {
  etat = nouvelEtat;
  debutEtat = maintenant;
  if (etat == ETAT_PREALERTE) totalPrealertes++;
  if (etat == ETAT_ALARME)    totalAlarmes++;

  Serial.print(">>> ETAT : ");
  Serial.println(nomEtat(etat));
}

void evaluerEtat(unsigned long maintenant) {
  bool pir = recent(tPir, maintenant, FENETRE_CORRELATION);
  bool son = recent(tSon, maintenant, FENETRE_CORRELATION);

  if (etat == ETAT_NORMAL) {
    if (pir && son)       changerEtat(ETAT_ALARME, maintenant);
    else if (pir || son)  changerEtat(ETAT_PREALERTE, maintenant);
  }
  else if (etat == ETAT_PREALERTE) {
    if (pir && son)         changerEtat(ETAT_ALARME, maintenant);
    else if (!pir && !son)  changerEtat(ETAT_NORMAL, maintenant);
  }
  else {  // ETAT_ALARME
    bool dureeMiniEcoulee = (maintenant - debutEtat >= DUREE_ALARME_MIN);
    if (dureeMiniEcoulee && !pir && !son) changerEtat(ETAT_NORMAL, maintenant);
  }
}

// ============================================================
//  Sorties : LED et buzzer
// ============================================================
void actionner(unsigned long maintenant) {
  if (etat == ETAT_NORMAL) {
    digitalWrite(PIN_LED, LOW);
    digitalWrite(PIN_BUZZER, LOW);
    etatClignot = false;
    return;
  }

  unsigned long periode = (etat == ETAT_ALARME) ? CLIGNOT_ALARME : CLIGNOT_PREALERTE;
  if (maintenant - dernierClignot >= periode) {
    dernierClignot = maintenant;
    etatClignot = !etatClignot;
  }

  digitalWrite(PIN_LED, etatClignot);
  bool buzzerActif = (etat == ETAT_ALARME) && !muet;
  digitalWrite(PIN_BUZZER, buzzerActif ? etatClignot : LOW);
}

// ============================================================
//  Commandes serie
// ============================================================
void afficherAide() {
  Serial.println("Commandes : s=statut  r=reinitialiser  m=muet on/off  h=aide");
}

void afficherStatut(unsigned long maintenant) {
  Serial.println("------------- STATUT -------------");
  Serial.print("Firmware       : "); Serial.println(FW_VERSION);
  Serial.print("Fonctionnement : "); Serial.print(maintenant / 1000); Serial.println(" s");
  Serial.print("Etat           : "); Serial.println(nomEtat(etat));
  if (maintenant < DUREE_CHAUFFE_PIR) {
    Serial.print("PIR en chauffe : encore ");
    Serial.print((DUREE_CHAUFFE_PIR - maintenant) / 1000);
    Serial.println(" s");
  }
  Serial.print("Buzzer         : "); Serial.println(muet ? "MUET" : "actif");
  Serial.print("Prealertes     : "); Serial.println(totalPrealertes);
  Serial.print("Alarmes        : "); Serial.println(totalAlarmes);
  Serial.print("Detections PIR : "); Serial.println(isrNbPir);
  Serial.print("Detections son : "); Serial.println(isrNbSon);
  Serial.println("----------------------------------");
}

void traiterCommandes(unsigned long maintenant) {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 's') {
      afficherStatut(maintenant);
    } else if (c == 'r') {
      tPir = 0;
      tSon = 0;
      totalPrealertes = 0;
      totalAlarmes = 0;
      changerEtat(ETAT_NORMAL, maintenant);
      Serial.println("Systeme reinitialise");
    } else if (c == 'm') {
      muet = !muet;
      Serial.println(muet ? "Buzzer : MUET" : "Buzzer : actif");
    } else if (c == 'h') {
      afficherAide();
    }
  }
}

// ============================================================
//  setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_SON_DO, INPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  digitalWrite(PIN_BUZZER, LOW);

  attachInterrupt(digitalPinToInterrupt(PIN_PIR), isrPir, RISING);
  int modeSon = (SON_NIVEAU_ACTIF == LOW) ? FALLING : RISING;
  attachInterrupt(digitalPinToInterrupt(PIN_SON_DO), isrSon, modeSon);

  Serial.println();
  Serial.print("Systeme d'alerte intrusion - firmware ");
  Serial.println(FW_VERSION);
  Serial.println("Chauffe du PIR : 60 s, patientez...");
  afficherAide();
}

void loop() {
  unsigned long maintenant = millis();

  traiterCommandes(maintenant);
  lirePir(maintenant);
  lireSon(maintenant);
  evaluerEtat(maintenant);
  actionner(maintenant);
}