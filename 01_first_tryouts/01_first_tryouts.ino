#include "MeMegaPi.h"

// Flaschenräumer: sucht im Spielfeld Flaschen und schiebt sie mit zwei Blecharmen
// pflugartig über die Grenzlinie aus dem Feld.
//
// Ablauf (siehe loop()):
//   MODE_FIND_BOUNDARY  geradeaus bis zur ersten frontalen Grenzlinie, dort wenden
//   MODE_HUNT           Flasche suchen und anfahren, dabei die Grenzlinie meiden
//   MODE_PUSH           Flasche geradeaus über die Grenzlinie schieben, dann wegdrehen

// =====================================================================================
//  Hardware
// =====================================================================================

// Fahrmotoren (Encoder) an SLOT2 und SLOT3. Sie sind spiegelverkehrt eingebaut,
// deshalb bekommt driveMotorB immer das umgekehrte Vorzeichen (siehe driveAtSpeed()).
MeEncoderOnBoard driveMotorA(SLOT2);
MeEncoderOnBoard driveMotorB(SLOT3);

// Lenkmotor (Encoder, positionsgeregelt) an SLOT1
MeEncoderOnBoard steeringMotor(SLOT1);

// Liniensensor: Sensor 1 = links, Sensor 2 = rechts
MeLineFollower lineFinder(PORT_5);

// Ultraschallsensor, fest nach vorne gerichtet. distanceCm() liefert ohne Echo
// (nichts in Reichweite oder Objekt unter ca. 3 cm) den Wert 400.
MeUltrasonicSensor ultrasonic(PORT_6);

// Lesbare Namen für die Rückgabewerte von lineFinder.readSensors()
// (S1 = links, S2 = rechts, IN = Sensor über der schwarzen Linie).
const uint8_t LINE_BOTH_SIDES = S1_IN_S2_IN;
const uint8_t LINE_LEFT_ONLY = S1_IN_S2_OUT;
const uint8_t LINE_RIGHT_ONLY = S1_OUT_S2_IN;
const uint8_t LINE_NONE = S1_OUT_S2_OUT;

// =====================================================================================
//  Konstanten
// =====================================================================================

// Takt der Hauptschleife: so lange wirkt ein Fahrbefehl, bevor neu ausgewertet wird.
const unsigned long LOOP_INTERVAL_MS = 200;

// --- Fahren ---
const float DRIVE_SPEED_RPM = 15;  // an der Abtriebswelle

// --- Lenkung (Grad an der Lenkmotor-Welle, nicht Radwinkel; positiv = links) ---
const float STEERING_SPEED_RPM = 250;
const long STEERING_CORRECTION_DEG = 300;        // Einschlag beim Zurücksetzen von der Linie
const long STEERING_FULL_LOCK_DEG = 360;         // voller Einschlag
const unsigned long STEERING_TIMEOUT_MS = 2000;  // falls die Lenkung ihr Ziel nie erreicht

// --- Flaschenerkennung ---
const float BOTTLE_DETECT_CM = 35.0;               // ab hier gilt ein Objekt als Flasche
const float BOTTLE_CONTACT_CM = 7.0;               // Flasche liegt zwischen den Armen
const unsigned long BOTTLE_SCAN_INTERVAL_MS = 50;  // Messtakt während der Suchdrehung

// --- Manöver (Fahrdauern, am Fahrzeug kalibrieren) ---
// Zurücksetzen, wenn nur ein Sensor die Linie sieht
const unsigned long LINE_BACK_AWAY_MS = 1250;

// Dreipunktwende, wenn beide Sensoren die Linie sehen
const unsigned long BOUNDARY_TURN_BACKWARD_MS = 3500;
const unsigned long BOUNDARY_TURN_FORWARD_MS = 3500;

// Dreipunktwende zum Suchen, wenn keine Flasche in Sicht ist
const unsigned long SEARCH_TURN_BACKWARD_MS = 2200;
const unsigned long SEARCH_TURN_FORWARD_MS = 2500;
const unsigned int SEARCH_TURNS_BEFORE_WIDENING = 5;  // danach werden die Suchdrehungen größer
const float SEARCH_TURN_WIDE_FACTOR = 1.3;

// Dreipunktwende nach dem Rausschieben (ca. 90° nach rechts)
const unsigned long AFTER_PUSH_TURN_BACKWARD_MS = 5000;
const unsigned long AFTER_PUSH_TURN_FORWARD_MS = 2000;

// =====================================================================================
//  Zustand
// =====================================================================================

enum Mode {
  MODE_FIND_BOUNDARY,
  MODE_HUNT,
  MODE_PUSH
};

Mode mode = MODE_FIND_BOUNDARY;

unsigned int failedSearchTurns = 0;  // Suchdrehungen ohne Fund in Folge
long steeringAngle = 0;              // aktueller Soll-Lenkwinkel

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

  // Makeblock-Standard: höhere PWM-Frequenz für leiseren, gleichmäßigeren Lauf.
  // Timer1 -> SLOT1 (Lenkung), Timer2 -> SLOT3 (driveMotorB), Timer3 -> SLOT4 (unbenutzt).
  // SLOT2 (driveMotorA) hängt an Timer4, der unverändert bleibt.
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
  TCCR3A = _BV(WGM30);
  TCCR3B = _BV(CS31) | _BV(WGM32);

  // Fahrmotoren (baugleich): 185 RPM, Getriebe 1:46
  driveMotorA.setPulse(7);
  driveMotorA.setRatio(46);
  driveMotorA.setSpeedPid(0.18, 0, 0);

  driveMotorB.setPulse(7);
  driveMotorB.setRatio(46);
  driveMotorB.setSpeedPid(0.18, 0, 0);

  // Lenkmotor: 86 RPM, Getriebe 1:75
  steeringMotor.setPulse(7);
  steeringMotor.setRatio(75);
  steeringMotor.setPosPid(1.8, 0, 1.2);
  steeringMotor.setSpeedPid(0.18, 0, 0);
  steeringMotor.setPosDeadBand(3);  // Default 10°: kleiner = bremst erst kurz vor dem Ziel

  // Die Einschaltposition gilt als Mitte (0°): Räder vor dem Start gerade ausrichten.
  steerStraight();
}

// Ein Durchlauf = 200 ms warten (der letzte Fahrbefehl wirkt weiter), dann ein Schritt des
// aktuellen Modus. Manöver (Dreipunktwende, Zurücksetzen, Lenken) laufen innerhalb dieses
// Schritts am Stück durch und blockieren so lange; der Takt geht erst danach weiter. So wird
// kein Manöver halb ausgeführt abgebrochen, z.B. mit vollem Einschlag mitten in der Wende.
// Währenddessen wird der Liniensensor nicht gelesen.
void loop() {
  waitWithMotorUpdate(LOOP_INTERVAL_MS);

  switch (mode) {
    case MODE_FIND_BOUNDARY: findBoundary();       break;
    case MODE_HUNT:          huntBottle();         break;
    case MODE_PUSH:          pushBottleOverLine(); break;
  }
}

// =====================================================================================
//  Modi
// =====================================================================================

// Start: geradeaus fahren, bis die Grenzlinie frontal erreicht ist
// (avoidBoundaryLine() wendet dort und schaltet in MODE_HUNT).
void findBoundary() {
  if (avoidBoundaryLine()) return;

  steerStraight();
  driveForward();
}

// Flaschenjagd mit einer Ultraschall-Messung pro Durchlauf. Die Grenzlinie hat Vorrang.
void huntBottle() {
  if (avoidBoundaryLine()) return;

  float distance = ultrasonic.distanceCm();

  if (isBottleAtArms(distance)) {
    Serial.println("Flasche zwischen den Armen -> schiebe sie raus");
    failedSearchTurns = 0;
    mode = MODE_PUSH;
  } else if (isBottleInSight(distance)) {
    Serial.print("Flasche erkannt (");
    Serial.print(distance);
    Serial.println(" cm) -> fahre darauf zu");
    failedSearchTurns = 0;
    steerStraight();
    driveForward();
  } else {
    searchForBottle();
  }
}

// Flasche geradeaus schieben, bis ein Liniensensor die Grenzlinie sieht (hier wird die Linie
// bewusst überfahren). Dann wegdrehen und weitersuchen.
void pushBottleOverLine() {
  if (lineFinder.readSensors() == LINE_NONE) {
    steerStraight();
    driveForward();
    return;
  }

  Serial.println("Grenzlinie erreicht -> Flasche rausgeräumt, drehe nach rechts");
  // Ohne Flaschen-Scan: die rausgeschobene Flasche steht noch direkt vor dem Sensor.
  threePointTurn(AFTER_PUSH_TURN_BACKWARD_MS, AFTER_PUSH_TURN_FORWARD_MS);
  stopDriveMotors();
  steerStraight();
  mode = MODE_HUNT;
}

// =====================================================================================
//  Verhalten
// =====================================================================================

// Reagiert auf die Grenzlinie. Rückgabe true, wenn eine Linie gesehen und ausgewichen wurde.
bool avoidBoundaryLine() {
  switch (lineFinder.readSensors()) {
    case LINE_BOTH_SIDES:
      Serial.println("Grenzlinie frontal -> Dreipunktwende");
      threePointTurn(BOUNDARY_TURN_BACKWARD_MS, BOUNDARY_TURN_FORWARD_MS);
      mode = MODE_HUNT;
      return true;

    case LINE_LEFT_ONLY:
      // Mit Links-Einschlag zurücksetzen schwenkt die Front nach rechts, weg von der Linie.
      Serial.println("Linie links -> nach rechts wegdrehen");
      backAwayFromLine(STEERING_CORRECTION_DEG);
      return true;

    case LINE_RIGHT_ONLY:
      Serial.println("Linie rechts -> nach links wegdrehen");
      backAwayFromLine(-STEERING_CORRECTION_DEG);
      return true;

    default:  // LINE_NONE
      return false;
  }
}

// Mit Lenkeinschlag zurücksetzen, dann langsam geradeaus weiterfahren.
void backAwayFromLine(long reverseSteeringDeg) {
  steerTo(reverseSteeringDeg);
  driveBackward();
  waitWithMotorUpdate(LINE_BACK_AWAY_MS);
  stopDriveMotors();
  steerStraight();
  driveForwardHalf();
}

// Dreipunktwende, die abbricht, sobald eine Flasche in Sicht kommt. Nach 5 erfolglosen
// Suchdrehungen in Folge werden sie größer.
void searchForBottle() {
  Serial.println("Keine Flasche in Sicht -> Suchdrehung");
  float factor = (failedSearchTurns >= SEARCH_TURNS_BEFORE_WIDENING) ? SEARCH_TURN_WIDE_FACTOR : 1.0;
  failedSearchTurns++;

  if (threePointTurnUntilBottleSeen(SEARCH_TURN_BACKWARD_MS * factor, SEARCH_TURN_FORWARD_MS * factor)) {
    // Fahrzeug steht; Räder gerade -> der nächste Durchlauf fährt direkt auf die Flasche zu.
    Serial.println("Flasche während der Suchdrehung erkannt -> anhalten");
    steerStraight();
  }
}

bool isBottleInSight(float distance) {
  return distance > 0 && distance < BOTTLE_DETECT_CM;
}

bool isBottleAtArms(float distance) {
  return isBottleInSight(distance) && distance < BOTTLE_CONTACT_CM;
}

// =====================================================================================
//  Dreipunktwende
// =====================================================================================
// Mit vollem Links-Einschlag zurücksetzen (die Front schwenkt nach rechts), dann mit vollem
// Rechts-Einschlag vorwärts. Ergebnis: das Fahrzeug zeigt danach weiter nach rechts.
// Die beiden Fahrdauern bestimmen, wie weit es sich dreht.

void threePointTurn(unsigned long backwardMs, unsigned long forwardMs) {
  startBackwardFullLeft();
  waitWithMotorUpdate(backwardMs);

  startForwardFullRight();
  waitWithMotorUpdate(forwardMs);
}

// Wie threePointTurn(), misst dabei aber laufend mit dem Ultraschall. Kommt eine Flasche in
// Sicht, hält das Fahrzeug sofort an. Rückgabe true, wenn eine Flasche gesehen wurde.
bool threePointTurnUntilBottleSeen(unsigned long backwardMs, unsigned long forwardMs) {
  startBackwardFullLeft();
  if (waitUntilBottleSeen(backwardMs)) return true;

  startForwardFullRight();
  return waitUntilBottleSeen(forwardMs);
}

void startBackwardFullLeft() {
  steerTo(STEERING_FULL_LOCK_DEG);
  driveBackward();
}

void startForwardFullRight() {
  steerTo(-STEERING_FULL_LOCK_DEG);
  driveForward();
}

// Wartet bis zu ms Millisekunden und misst dabei alle BOTTLE_SCAN_INTERVAL_MS.
// Bei einer erkannten Flasche wird sofort angehalten und true zurückgegeben.
bool waitUntilBottleSeen(unsigned long ms) {
  unsigned long start = millis();
  unsigned long lastScan = 0;
  while (millis() - start < ms) {
    updateMotors();
    if (millis() - lastScan >= BOTTLE_SCAN_INTERVAL_MS) {
      lastScan = millis();
      if (isBottleInSight(ultrasonic.distanceCm())) {
        stopDriveMotors();
        return true;
      }
    }
  }
  return false;
}

// =====================================================================================
//  Motor-Regelung
// =====================================================================================

// Encoder-PID aller Motoren. Muss regelmäßig laufen, sonst wird die PWM nicht nachgeführt.
void updateMotors() {
  driveMotorA.loop();
  driveMotorB.loop();
  steeringMotor.loop();
}

// Wie delay(), hält aber die Encoder-PID am Laufen. Die Motoren fahren dabei weiter.
void waitWithMotorUpdate(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    updateMotors();
  }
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

// Lenkt auf einen absoluten Winkel und wartet, bis der Encoder ihn erreicht hat.
// Gelenkt wird im Stand: die Fahrmotoren werden angehalten und bleiben aus.
void steerTo(long angleDeg) {
  stopDriveMotors();
  steeringAngle = constrain(angleDeg, -STEERING_FULL_LOCK_DEG, STEERING_FULL_LOCK_DEG);
  steeringMotor.moveTo(steeringAngle, STEERING_SPEED_RPM);
  waitForSteering();
  Serial.print("Lenkung Soll: ");
  Serial.print(steeringAngle);
  Serial.print(" Ist: ");
  Serial.println(steeringMotor.getCurPos());
}

// Lenkung auf Mitte, ohne die Fahrmotoren anzuhalten (geht auch während der Fahrt).
void steerStraight() {
  steeringAngle = 0;
  steeringMotor.moveTo(0, STEERING_SPEED_RPM);
  waitForSteering();
}

// Blockiert, bis der Zielwinkel erreicht ist oder STEERING_TIMEOUT_MS abläuft.
void waitForSteering() {
  unsigned long start = millis();
  while (!steeringMotor.isTarPosReached() && millis() - start < STEERING_TIMEOUT_MS) {
    updateMotors();
  }
}
