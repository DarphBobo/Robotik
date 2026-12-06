#include "MeMegaPi.h"

// =====================================================================================
//  Hardware
// =====================================================================================

// Fahr-Motoren an SLOT2 und SLOT3 (Encoder-Motoren). Sie sind spiegelverkehrt eingebaut,
// deshalb bekommt driveMotorB in allen Fahr-Funktionen das umgekehrte Vorzeichen.
MeEncoderOnBoard driveMotorA(SLOT2);
MeEncoderOnBoard driveMotorB(SLOT3);

// Lenk-Motor an SLOT1 (Encoder-Motor, positionsgeregelt)
MeEncoderOnBoard steeringMotor(SLOT1);

// Linienfolger-Sensor (Sensor 1 = links, Sensor 2 = rechts)
MeLineFollower lineFinder(PORT_5);

// Ultraschallsensor, fest nach vorne gerichtet (Flaschenerkennung)
MeUltrasonicSensor ultrasonic(PORT_6);

// Vorne sitzen zwei Blecharme (kein Greifer mehr): die Flasche wird zwischen ihnen
// pflugartig vor dem Fahrzeug hergeschoben und so über die Grenzlinie aus dem Feld geräumt.

// =====================================================================================
//  Konstanten
// =====================================================================================

// Fahr-Geschwindigkeit in U/min (bezogen auf die Abtriebswelle nach dem Getriebe)
const float DRIVE_SPEED_RPM = 15;

// Bis zu dieser Entfernung (cm) wird ein Objekt vor dem Sensor als Flasche gewertet.
const float BOTTLE_DETECT_CM = 35.0;

// Messintervall des Ultraschalls während der Suchdrehung (die Drehung bricht ab, sobald eine Flasche
// in Sicht kommt).
const unsigned long BOTTLE_SCAN_INTERVAL_MS = 50;

// Ab dieser Entfernung (cm) liegt die Flasche zwischen den Blecharmen -> Schieben beginnt.
const float BOTTLE_CONTACT_CM = 7.0;

// Unterhalb ca. 3 cm misst der Ultraschall nicht mehr (liefert dann 400 = "nichts"). War die Flasche
// zuletzt näher als dieser Wert und ist dann "weg", ist sie zu nah für den Sensor -> Schieben beginnt.
const float BOTTLE_CLOSE_CM = 15.0;

// So viele Fehlmessungen in Folge (je LOOP_INTERVAL_MS), bis eine angefahrene Flasche als verloren
// gilt. Einzelne Aussetzer (runde Flasche reflektiert schlecht) unterbrechen die Anfahrt so nicht.
const uint8_t BOTTLE_LOST_READINGS = 5;

// Ausrollzeit nach dem Anhalten in der Suchdrehung, bevor die Räder gerade gestellt werden.
const unsigned long STOP_SETTLE_MS = 300;

// Lenk-Geschwindigkeit in U/min für den Encoder-Motor
const float STEERING_SPEED_RPM = 250;

// Lenkwinkel in Grad an der Lenkmotor-Welle (nicht Radwinkel). Positiv = links, negativ = rechts.
const long STEERING_CORRECTION_DEG = 300;  // Korrektur an der Grenzlinie
const long STEERING_MAX_ANGLE_DEG = 360;   // voller Einschlag


// Max. Wartezeit auf das Erreichen eines Lenkwinkels (verhindert Festhängen bei blockierter Lenkung).
const unsigned long STEERING_TIMEOUT_MS = 2000;

// Pause pro loop()-Durchlauf, damit die zuletzt gesetzte Fahrt eine Weile wirkt.
const unsigned long LOOP_INTERVAL_MS = 200;

// Zurücksetzen nach einseitigem Linienkontakt
const unsigned long LINE_CORRECTION_BACKWARD_MS = 1250;

// Wendemanöver bei frontalem Linienkontakt (große Drehung nach rechts)
const unsigned long BOUNDARY_TURN_BACKWARD_MS = 3500;
const unsigned long BOUNDARY_TURN_FORWARD_MS = 3500;

// Suchdrehung, wenn keine Flasche in Sicht ist
const unsigned long SEARCH_TURN_BACKWARD_MS = 2200;
const unsigned long SEARCH_TURN_FORWARD_MS = 2500;

// Nach dem Rausräumen: Flasche noch ein Stück über die Linie schieben, dann gerade
// zurücksetzen (Arme lösen sich von der Flasche) und ca. 90° nach rechts drehen.
// Alle drei Werte am echten Fahrzeug kalibrieren!
const unsigned long PUSH_PAST_LINE_MS = 600;
const unsigned long RETREAT_MS = 5200;
const unsigned long TURN_90_BACKWARD_MS = 1500;
const unsigned long TURN_90_FORWARD_MS = 1500;

// =====================================================================================
//  Zustand
// =====================================================================================

enum Mode {
  MODE_FIND_BOUNDARY,  // Start: geradeaus bis zur ersten (frontalen) Grenzlinie
  MODE_HUNT,           // Flaschen suchen und anfahren, Grenzlinie wird gemieden
  MODE_PUSH            // Flasche liegt zwischen den Armen -> bis über die Grenzlinie schieben
};

Mode mode = MODE_FIND_BOUNDARY;

// Anfahrt auf eine erkannte Flasche läuft.
bool trackingBottle = false;

// Zuletzt gemessene Flaschen-Entfernung (cm) und Fehlmessungen in Folge während der Anfahrt.
float lastBottleDistance = BOTTLE_DETECT_CM;
uint8_t missedBottleReadings = 0;

// Aktueller Soll-Lenkwinkel in Grad
long steeringAngle = 0;

// Anzahl erfolgloser Suchdrehungen in Folge; ab 5 wird weiter gedreht. Zurückgesetzt, sobald
// eine Flasche in Sicht ist.
unsigned int countBottleHuntMoves = 0;


// =====================================================================================
//  Encoder-Interrupts
// =====================================================================================

// Bei steigender Flanke auf Kanal A gibt der Pegel von Kanal B die Drehrichtung an.
void isr_process_driveEncoderA() {
  if (digitalRead(driveMotorA.getPortB()) == 0) driveMotorA.pulsePosMinus();
  else driveMotorA.pulsePosPlus();
}

void isr_process_driveEncoderB() {
  if (digitalRead(driveMotorB.getPortB()) == 0) driveMotorB.pulsePosMinus();
  else driveMotorB.pulsePosPlus();
}

void isr_process_steeringEncoder() {
  if (digitalRead(steeringMotor.getPortB()) == 0) steeringMotor.pulsePosMinus();
  else steeringMotor.pulsePosPlus();
}

// =====================================================================================
//  Setup & Hauptschleife
// =====================================================================================

void setup() {
  Serial.begin(9600);
  Serial.println("=== Makeblock MegaPi gestartet ===");

  attachInterrupt(driveMotorA.getIntNum(), isr_process_driveEncoderA, RISING);
  attachInterrupt(driveMotorB.getIntNum(), isr_process_driveEncoderB, RISING);
  attachInterrupt(steeringMotor.getIntNum(), isr_process_steeringEncoder, RISING);

  // Standard-Encoder-Setup von Makeblock: PWM-Frequenz hochsetzen (leiserer, gleichmäßigerer Lauf).
  // Timer1 -> Pin 12 (SLOT1, Lenkung), Timer2 -> Pin 9 (SLOT3, driveMotorB),
  // Timer3 -> Pin 5 (SLOT4, unbenutzt). SLOT2 (driveMotorA) nutzt Timer4, der nicht umgestellt wird.
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
  TCCR3A = _BV(WGM30);
  TCCR3B = _BV(CS31) | _BV(WGM32);

  // Fahr-Motoren (beide baugleich): 185 RPM, Ratio 1:46
  driveMotorA.setPulse(7);
  driveMotorA.setRatio(46);
  driveMotorA.setSpeedPid(0.18, 0, 0);

  driveMotorB.setPulse(7);
  driveMotorB.setRatio(46);
  driveMotorB.setSpeedPid(0.18, 0, 0);

  // Lenkmotor: 86 RPM, Ratio 1:75
  steeringMotor.setPulse(7);
  steeringMotor.setRatio(75);
  steeringMotor.setPosPid(1.8, 0, 1.2);
  steeringMotor.setSpeedPid(0.18, 0, 0);
  // Kleineres Deadband (Default 10°) -> Lenkung bremst erst kurz vor dem Ziel ab.
  steeringMotor.setPosDeadBand(3);

  // Die Position beim Einschalten gilt als Mittelstellung (0°) - Räder vor dem Start gerade ausrichten.
  steerStraight();
}

void loop() {
  delayWithMotorUpdate(LOOP_INTERVAL_MS);

  if (mode == MODE_PUSH) {
    pushBottleOut();
  } else {
    patrolField();
  }
}

// =====================================================================================
//  Motor-Regelung
// =====================================================================================

// Encoder-PID aller Motoren; muss regelmäßig laufen, sonst wird die PWM nicht aktualisiert.
void updateMotors() {
  driveMotorA.loop();
  driveMotorB.loop();
  steeringMotor.loop();
}

// Wie delay(), hält aber die Encoder-PID am Laufen.
void delayWithMotorUpdate(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    updateMotors();
  }
}

// =====================================================================================
//  Verhalten
// =====================================================================================

// Die Linie ist die Spielfeldgrenze und wird gemieden. Ohne Linie in Sicht wird
// (im Jagd-Modus) nach Flaschen gesucht, sonst geradeaus gefahren.
void patrolField() {
  switch (lineFinder.readSensors()) {
    case S1_IN_S2_IN:
      // Frontal auf die Grenzlinie -> großes Wendemanöver, danach (weiter) Flaschenjagd.
      Serial.println("Grenzlinie frontal -> Wendemanöver");
      turnRight(BOUNDARY_TURN_BACKWARD_MS, BOUNDARY_TURN_FORWARD_MS, false);
      mode = MODE_HUNT;
      break;

    case S1_IN_S2_OUT:
      // Linie links: mit Links-Einschlag zurücksetzen schwenkt die Front nach rechts, weg von der Linie.
      Serial.println("Linie links -> nach rechts wegdrehen");
      backAwayFromLine(STEERING_CORRECTION_DEG);
      break;

    case S1_OUT_S2_IN:
      // Linie rechts: spiegelbildlich.
      Serial.println("Linie rechts -> nach links wegdrehen");
      backAwayFromLine(-STEERING_CORRECTION_DEG);
      break;

    case S1_OUT_S2_OUT:
      if (mode == MODE_HUNT) {
        huntBottle();
      } else {
        steerStraight();
        driveForward();
      }
      break;
  }
}

// Mit Lenkeinschlag zurücksetzen und danach langsam geradeaus weiterfahren.
void backAwayFromLine(long steeringDeg) {
  steerTo(steeringDeg);
  driveBackward();
  delayWithMotorUpdate(LINE_CORRECTION_BACKWARD_MS);
  stopDriveMotors();
  steerStraight();
  driveForwardHalf();
}

// Der Sensor zeigt fest nach vorne und kann nicht zwischen links/rechts unterscheiden:
//   - Flasche zwischen den Armen -> Schiebe-Modus
//   - Flasche erkannt            -> geradeaus darauf zufahren (auch über einzelne Fehlmessungen hinweg)
//   - nichts in Sicht            -> Suchdrehung, die bei einer erkannten Flasche sofort abbricht
// Hinweis: distanceCm() liefert ohne Echo (nichts in Reichweite ODER zu nah) 400, nie 0.
void huntBottle() {
  float distance = ultrasonic.distanceCm();

  if (isBottleDistance(distance)) {
    lastBottleDistance = distance;
    missedBottleReadings = 0;
    countBottleHuntMoves = 0;

    if (distance < BOTTLE_CONTACT_CM) {
      startPushing();
      return;
    }
    if (!trackingBottle) Serial.println("Flasche erkannt -> fahre darauf zu");
    trackingBottle = true;
    Serial.print("Flasche: ");
    Serial.print(distance);
    Serial.println(" cm");
    steerStraight();
    driveForward();
    return;
  }

  if (trackingBottle) {
    // Flasche war eben noch ganz nah -> jetzt unterhalb der Mindest-Messdistanz.
    if (lastBottleDistance < BOTTLE_CLOSE_CM) {
      startPushing();
      return;
    }
    // Einzelne Fehlmessung: geradeaus weiterfahren statt sofort neu zu suchen.
    missedBottleReadings++;
    if (missedBottleReadings < BOTTLE_LOST_READINGS) {
      steerStraight();
      driveForward();
      return;
    }
    Serial.println("Flasche verloren");
    trackingBottle = false;
  }

  Serial.println("Keine Flasche in Sicht -> Suchdrehung");
  float factor = (countBottleHuntMoves > 4) ? 1.3 : 1.0;
  countBottleHuntMoves += 1;

  if (turnRight(SEARCH_TURN_BACKWARD_MS * factor, SEARCH_TURN_FORWARD_MS * factor, true)) {
    // Erst ausrollen lassen, dann Räder gerade stellen -> nächster Durchlauf fährt geradeaus darauf zu.
    Serial.println("Flasche während der Suchdrehung erkannt -> anhalten");
    delayWithMotorUpdate(STOP_SETTLE_MS);
    steerStraight();
    trackingBottle = true;
    missedBottleReadings = 0;
  }
}

void startPushing() {
  Serial.println("Flasche zwischen den Armen -> schiebe sie raus");
  trackingBottle = false;
  missedBottleReadings = 0;
  countBottleHuntMoves = 0;
  mode = MODE_PUSH;
}

bool isBottleDistance(float distance) {
  return distance > 0 && distance < BOTTLE_DETECT_CM;
}

// Schiebt die Flasche geradeaus, bis ein Liniensensor die Grenzlinie meldet (die Linie wird
// hier bewusst überfahren). Dann Flasche ganz rausschieben, zurücksetzen, ~90° nach rechts
// drehen und weitere Flaschen suchen.
void pushBottleOut() {
  if (lineFinder.readSensors() == S1_OUT_S2_OUT) {
    steerStraight();
    driveForward();
    return;
  }

  Serial.println("Grenzlinie erreicht -> Flasche rausgeräumt");
  steerStraight();
  // driveForward();
  // delayWithMotorUpdate(PUSH_PAST_LINE_MS);

  // driveBackward();
  // delayWithMotorUpdate(RETREAT_MS);

  Serial.println("Drehe ~90° nach rechts, suche nächste Flasche");
  // Ohne Flaschen-Scan: die gerade rausgeschobene Flasche steht noch direkt vor dem Sensor.
  turnRight(5000, 2000, false);
  stopDriveMotors();
  steerStraight();
  mode = MODE_HUNT;
}

// Dreipunktwende nach rechts: mit vollem Links-Einschlag zurücksetzen (Front schwenkt nach rechts),
// dann mit vollem Rechts-Einschlag vorwärts. Die Fahrdauern bestimmen den Drehwinkel.
// Mit scanForBottle bricht die Drehung ab, sobald eine Flasche in Sicht kommt (Rückgabe true,
// Fahrzeug steht dann still).
bool turnRight(unsigned long backwardMs, unsigned long forwardMs, bool scanForBottle) {
  steerTo(STEERING_MAX_ANGLE_DEG);
  driveBackward();
  if (waitWhileDriving(backwardMs, scanForBottle)) return true;

  steerTo(-STEERING_MAX_ANGLE_DEG);
  driveForward();
  return waitWhileDriving(forwardMs, scanForBottle);
}

// Wie delayWithMotorUpdate(); mit scanForBottle wird dabei regelmäßig gemessen und bei einer
// erkannten Flasche sofort angehalten (Rückgabe true).
bool waitWhileDriving(unsigned long ms, bool scanForBottle) {
  if (!scanForBottle) {
    delayWithMotorUpdate(ms);
    return false;
  }

  unsigned long start = millis();
  unsigned long lastScan = 0;
  while (millis() - start < ms) {
    updateMotors();
    if (millis() - lastScan >= BOTTLE_SCAN_INTERVAL_MS) {
      lastScan = millis();
      float distance = ultrasonic.distanceCm();
      if (isBottleDistance(distance)) {
        lastBottleDistance = distance;
        stopDriveMotors();
        return true;
      }
    }
  }
  return false;
}

// =====================================================================================
//  Fahren
// =====================================================================================

void driveAtSpeed(float rpm) {
  driveMotorA.runSpeed(rpm);
  driveMotorB.runSpeed(-rpm);
}

void driveForward() {
  driveAtSpeed(DRIVE_SPEED_RPM);
}
void driveForwardHalf() {
  driveAtSpeed(DRIVE_SPEED_RPM / 2);
}
void driveBackward() {
  driveAtSpeed(-DRIVE_SPEED_RPM);
}
void stopDriveMotors() {
  driveAtSpeed(0);
}

// =====================================================================================
//  Lenkung
// =====================================================================================

// Fährt die Lenkung auf einen absoluten Winkel und wartet, bis der Encoder ihn erreicht hat.
// Gelenkt wird nur im Stand: die Fahr-Motoren werden angehalten und bleiben danach aus.
void steerTo(long angleDeg) {
  stopDriveMotors();
  steeringAngle = constrain(angleDeg, -STEERING_MAX_ANGLE_DEG, STEERING_MAX_ANGLE_DEG);
  steeringMotor.moveTo(steeringAngle, STEERING_SPEED_RPM);
  waitForSteering();
  Serial.print("Lenkung Soll: ");
  Serial.print(steeringAngle);
  Serial.print(" Ist: ");
  Serial.println(steeringMotor.getCurPos());
}

// Lenkung auf Mittelstellung, ohne die Fahr-Motoren anzuhalten (Lenken während der Fahrt).
void steerStraight() {
  steeringAngle = 0;
  steeringMotor.moveTo(0, STEERING_SPEED_RPM);
  waitForSteering();
}

// Blockiert, bis der Zielwinkel erreicht ist (oder STEERING_TIMEOUT_MS abgelaufen ist).
void waitForSteering() {
  unsigned long start = millis();
  while (!steeringMotor.isTarPosReached() && millis() - start < STEERING_TIMEOUT_MS) {
    updateMotors();
  }
}
