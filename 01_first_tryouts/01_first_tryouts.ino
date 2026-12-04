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

// Ultraschallsensor, fest nach vorne gerichtet (Hinderniserkennung, z.B. Flasche)
MeUltrasonicSensor ultrasonic(PORT_6);

// Greifer (Makeblock Robot Gripper): ein Getriebemotor mit Schneckengetriebe, kein Servo -
// daher über Laufzeit statt Zielwinkel angesteuert. Das Schneckengetriebe hält die Position
// von selbst, sobald der Motor stoppt (kein Strom zum Halten nötig).
// MeMegaPiDCMotor gripper(PORT4B);

// =====================================================================================
//  Konstanten
// =====================================================================================

// Greifer: Motor-Geschwindigkeit (0-255) und Laufzeit zum vollständigen Öffnen/Schließen; am echten
// Greifer kalibrieren (z.B. Zeit erhöhen, bis er spürbar am Anschlag ist, dann etwas Puffer abziehen).
const uint8_t GRIPPER_MOTOR_SPEED = 150;
const unsigned long GRIPPER_ACTUATE_MS = 2500;

// Fahr-Geschwindigkeit in U/min (bezogen auf die Abtriebswelle nach dem Getriebe)
const float DRIVE_SPEED_RPM = 15;

// Bis zu dieser Entfernung (in cm) wird ein Objekt vor dem Sensor als Flasche gewertet.
const float BOTTLE_DETECT_CM = 35.0;

// Ab dieser (kleineren) Entfernung gilt die Flasche als in Greifreichweite -> zugreifen statt weiterfahren.
const float BOTTLE_GRAB_CM = 7.0;

// Lenk-Geschwindigkeit in U/min für den Encoder-Motor
const float STEERING_SPEED_RPM = 250;

// Lenkwinkel pro Korrekturschritt sowie der max. Lenkeinschlag. Die Angaben sind Grad an der
// Lenkmotor-Welle, nicht Radwinkel. Da STEP (300) > MAX/2, wird der zweite Schritt in dieselbe
// Richtung auf MAX (360) begrenzt - zweimal steerLeft() = voller Einschlag links.
const long STEERING_STEP_DEG = 300;
const long STEERING_MAX_ANGLE_DEG = 360;

// Max. Wartezeit auf das Erreichen eines Lenkwinkels; verhindert ein Festhängen in
// waitForSteering(), falls die Lenkung blockiert oder das Ziel nie exakt erreicht wird.
const unsigned long STEERING_TIMEOUT_MS = 2000;

// =====================================================================================
//  Zustand
// =====================================================================================

// Steuert, ob im Fall "keine Linie in Sicht" nach Flaschen gesucht (true) oder nur geradeaus
// gefahren wird (false). Steht aktuell bereits ab Start auf true, d.h. die Flaschenjagd läuft
// sofort; zusätzlich wird es nach jedem Ausweichmanöver an der doppelten Linie (erneut) gesetzt.
bool bottleHuntActive = true;

// true, sobald der Greifer die Flasche gefasst hat -> Fahrzeug trägt sie aktiv aus dem Feld
// und ignoriert dabei bewusst die Grenzlinien-Vermeidung (die Linie soll hier überquert werden).
bool bottleGrabbed = false;

// true, nachdem die Flasche draußen abgelegt wurde -> Fahrzeug bleibt stehen, Aufgabe erledigt.
bool missionComplete = false;

// War im letzten Aufruf eine Flasche innerhalb BOTTLE_DETECT_CM in Sicht. Wird gebraucht, weil
// distanceCm() bei zu kleinem Abstand (Flasche direkt vor dem Sensor, unterhalb dessen
// Mindest-Messdistanz) genau wie bei "nichts in Reichweite" eine 0 liefert - ohne dieses Merken
// würde das Auto direkt vor der Flasche fälschlich in den Such-Zweig springen statt zuzugreifen.
bool trackingBottle = false;

// Aktuell angefahrener Soll-Lenkwinkel in Grad (negativ = rechts; positiv = links).
long steeringAngle = 0;

// =====================================================================================
//  Encoder-Interrupts
// =====================================================================================

// Interrupt Service Routinen für die Encoder (Pulszählung, von der Library benötigt).
// Bei steigender Flanke auf Kanal A gibt der Pegel von Kanal B die Drehrichtung an.
void isr_process_driveEncoderA() {
  if (digitalRead(driveMotorA.getPortB()) == 0) {
    driveMotorA.pulsePosMinus();
  } else {
    driveMotorA.pulsePosPlus();
  }
}

void isr_process_driveEncoderB() {
  if (digitalRead(driveMotorB.getPortB()) == 0) {
    driveMotorB.pulsePosMinus();
  } else {
    driveMotorB.pulsePosPlus();
  }
}

void isr_process_steeringEncoder() {
  if (digitalRead(steeringMotor.getPortB()) == 0) {
    steeringMotor.pulsePosMinus();
  } else {
    steeringMotor.pulsePosPlus();
  }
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
  // Timer3 -> Pin 5 (SLOT4, derzeit kein Encoder-Motor dort).
  // Hinweis: SLOT2 (driveMotorA) nutzt Pin 8 / Timer4, der hier nicht umgestellt wird.
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
  TCCR3A = _BV(WGM30);
  TCCR3B = _BV(CS31) | _BV(WGM32);

  // Fahr-Motoren-Aufdruck (beide baugleich): 185 RPM, Ratio 1:46.
  // setPulse = Encoder-Impulse pro Motorumdrehung, setRatio = Getriebeuntersetzung.
  driveMotorA.setPulse(7);
  driveMotorA.setRatio(46);
  driveMotorA.setSpeedPid(0.18, 0, 0);

  driveMotorB.setPulse(7);
  driveMotorB.setRatio(46);
  driveMotorB.setSpeedPid(0.18, 0, 0);

  // Lenkmotor-Aufdruck: 86 RPM, Ratio 1:75 (abweichend von den Fahr-Motoren)
  steeringMotor.setPulse(7);
  steeringMotor.setRatio(75);
  steeringMotor.setPosPid(1.8, 0, 1.2);
  steeringMotor.setSpeedPid(0.18, 0, 0);
  // Deadband verkleinert (Default 10°): moveTo()'s Abbremsrampe bremst ab
  // (pos_error - deadband) ab, ein kleineres Deadband hält die Lenkung
  // länger auf Geschwindigkeit, bevor sie kurz vor dem Ziel abbremst.
  steeringMotor.setPosDeadBand(3);

  // Die Position beim Einschalten gilt als Lenk-Mittelstellung (0°) - Räder also vor dem
  // Start gerade ausrichten.
  steeringMotor.moveTo(0, STEERING_SPEED_RPM);
  waitForSteering();

  //openGripper();
}

void loop() {
  // Kurze Pause pro Durchlauf, damit die zuletzt gesetzte Fahrt eine Weile wirkt,
  // bevor die Sensoren erneut ausgewertet werden.
  delayWithMotorUpdate(200);

  if (missionComplete) {
    stopDriveMotor();
    return;
  }

  // Sobald die Flasche gegriffen ist, hat das Verlassen des Feldes Vorrang vor allem
  // anderen - die sonst geltende Grenzlinien-Vermeidung wird hier bewusst übersprungen.
  if (bottleGrabbed) {
    carryBottleOut();
    return;
  }

  // Läuft immer, solange noch nichts gegriffen wurde: die Linie markiert die Spielfeldgrenze,
  // die nie verlassen werden darf und hat deshalb Vorrang vor der Flaschenjagd.
  followLine();
}

// =====================================================================================
//  Hilfsfunktionen Motor-Regelung
// =====================================================================================

// Ruft die Encoder-PID aller drei Motoren auf; muss regelmäßig laufen, sonst wird PWM nicht aktualisiert.
void updateMotors() {
  driveMotorA.loop();
  driveMotorB.loop();
  steeringMotor.loop();
}

// Wartet wie delay(), hält aber die Encoder-PID am Laufen statt zu blockieren.
void delayWithMotorUpdate(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    updateMotors();
  }
}

// =====================================================================================
//  Verhalten
// =====================================================================================

// Wertet den Linienfolger aus. Die Linie ist die Spielfeldgrenze: wird sie berührt, setzt das
// Fahrzeug zurück und dreht vom Rand weg; ohne Linie in Sicht übernimmt die Flaschenjagd.
void followLine() {
  int sensorState = lineFinder.readSensors();
  switch (sensorState) {
    case S1_IN_S2_IN:
      // Frontal auf die Grenzlinie gefahren -> großes Wendemanöver.
      Serial.println("Beide Sensoren auf der Linie: ");
      turnAround(3500, 3500);

      Serial.println("Rückwärtsmanöver abgeschlossen -> (weiter) im Flaschen-Jagd-Modus");
      bottleHuntActive = true;
      break;

    case S1_IN_S2_OUT:
      // Linie links: mit Links-Einschlag zurücksetzen schwenkt die Front nach rechts, weg von der Linie.
      Serial.println("Linker Sensor (S1) auf der Fahrbahnlinie: zu weit links, Lenkung nach rechts einschlagen");
      steerLeft();
      driveBackward();
      delayWithMotorUpdate(1250);
      stopDriveMotor();
      steerStraight();
      driveForwardHalf();
      break;

    case S1_OUT_S2_IN:
      // Linie rechts: spiegelbildlich zum Fall oben.
      Serial.println("Rechter Sensor (S2) auf der Fahrbahnlinie: zu weit rechts, Lenkung nach links einschlagen");
      steerRight();
      driveBackward();
      delayWithMotorUpdate(1250);
      stopDriveMotor();
      steerStraight();
      driveForwardHalf();
      break;

    case S1_OUT_S2_OUT:
      // Keine Grenzlinie in Sicht: solange noch nicht im Jagd-Modus, normale Liniensuche;
      // danach übernimmt die Flaschenjagd, bis wieder eine Grenzlinie erkannt wird (Fälle oben).
      if (bottleHuntActive) {
        huntBottle();
      } else {
        Serial.println("Beide Sensoren außerhalb der Linie: Linie wird gesucht");
        steerStraight();
        driveForward();
      }
      break;

    default:
      break;
  }
}

// Wird von followLine() im Fall S1_OUT_S2_OUT aufgerufen, sobald bottleHuntActive gesetzt ist -
// also nur, wenn gerade keine Grenzlinie in Sicht ist.
// Der Sensor zeigt fest nach vorne und kann keine Richtung (links/rechts) unterscheiden. Ablauf:
//   - Flasche in Greifweite   -> anhalten und greifen (danach übernimmt carryBottleOut())
//   - Flasche erkannt         -> geradeaus darauf zufahren
//   - nichts in Sicht         -> Wendemanöver, um in eine neue Richtung zu "schauen"
void huntBottle() {
  float distance = ultrasonic.distanceCm();
  steerStraight();

  // distance == 0 heißt entweder "nichts gemessen" oder "zu nah" - nur in Kombination mit
  // trackingBottle (Flasche war zuletzt sichtbar) wird es als "zu nah" interpretiert.
  bool bottleInGrabRange = (distance > 0 && distance < BOTTLE_GRAB_CM) || (distance == 0 && trackingBottle);

  if (bottleInGrabRange) {
    Serial.println("Flasche in Greifweite -> greife zu");
    stopDriveMotor();
    //closeGripper();
    bottleGrabbed = true;
    trackingBottle = false;
  } else if (distance > 0 && distance < BOTTLE_DETECT_CM) {
    Serial.print("Flasche erkannt (");
    Serial.print(distance);
    Serial.println(" cm) -> fahre darauf zu");
    trackingBottle = true;
    steerStraight();
    driveForward();
  } else {
    trackingBottle = false;
    Serial.println("Keine Flasche in Sicht -> Wendemanöver, suche in neuer Richtung");
    turnAround(1200, 1500);
  }
}

// Wird aufgerufen, solange bottleGrabbed gesetzt ist. Fährt geradeaus, bis der Liniensensor wieder
// S1_IN_S2_IN meldet (doppelt auf der Grenzlinie) - das ist diesmal kein Grund zum Ausweichen,
// sondern das Signal "Feldgrenze erreicht", an dem die Flasche losgelassen wird.
void carryBottleOut() {
  steerStraight();
  int sensorState = lineFinder.readSensors();
  if (sensorState == S1_IN_S2_IN) {
    Serial.println("Grenzlinie erreicht -> lasse Flasche los, Mission abgeschlossen");
    stopDriveMotor();
    //openGripper();
    bottleGrabbed = false;
    missionComplete = true;
    return;
  }
  driveForward();
}

// Wendemanöver (Dreipunktwende): mit vollem Links-Einschlag zurücksetzen, dann mit vollem
// Rechts-Einschlag vorwärts fahren. Ergebnis ist eine deutliche Drehung nach rechts.
// backwardMs / forwardMs = Fahrdauer der beiden Teilstücke.
void turnAround(unsigned long backwardMs, unsigned long forwardMs) {
  stopDriveMotor();
  steerLeft();
  steerLeft();
  driveBackward();
  delayWithMotorUpdate(backwardMs);

  stopDriveMotor();
  steerStraight();
  steerRight();
  steerRight();
  driveForward();
  delayWithMotorUpdate(forwardMs);
}

// =====================================================================================
//  Fahren
// =====================================================================================

void driveForward() {
  driveMotorA.runSpeed(DRIVE_SPEED_RPM);
  driveMotorB.runSpeed(-DRIVE_SPEED_RPM);
}

// Vorwärts mit halber Geschwindigkeit (nach kleinen Korrekturen an der Linie).
void driveForwardHalf() {
  driveMotorA.runSpeed(DRIVE_SPEED_RPM / 2);
  driveMotorB.runSpeed(-DRIVE_SPEED_RPM / 2);
}

void driveBackward() {
  driveMotorA.runSpeed(-DRIVE_SPEED_RPM);
  driveMotorB.runSpeed(DRIVE_SPEED_RPM);
}

void stopDriveMotor() {
  driveMotorA.runSpeed(0);
  driveMotorB.runSpeed(0);
}

// =====================================================================================
//  Lenkung
// =====================================================================================

// Fährt den Soll-Lenkwinkel um deltaDeg weiter und wartet, bis der Encoder-Motor
// die Zielposition tatsächlich erreicht hat (closed-loop statt Zeitschätzung).
// Die Fahr-Motoren werden dafür angehalten (Lenken nur im Stand) und bleiben danach aus.
void steer(long deltaDeg) {
  stopDriveMotor();
  steeringAngle = constrain(steeringAngle + deltaDeg, -STEERING_MAX_ANGLE_DEG, STEERING_MAX_ANGLE_DEG);
  steeringMotor.moveTo(steeringAngle, STEERING_SPEED_RPM);
  waitForSteering();
  Serial.print("Lenkung Soll: ");
  Serial.print(steeringAngle);
  Serial.print(" Ist: ");
  Serial.println(steeringMotor.getCurPos());
}

// Blockiert, bis der Lenkmotor den zuletzt per moveTo() gesetzten Zielwinkel erreicht hat
// (oder STEERING_TIMEOUT_MS abgelaufen ist).
void waitForSteering() {
  unsigned long start = millis();
  while (!steeringMotor.isTarPosReached() && millis() - start < STEERING_TIMEOUT_MS) {
    updateMotors();
  }
}

void steerLeft() {
  steer(STEERING_STEP_DEG);
}

void steerRight() {
  steer(-STEERING_STEP_DEG);
}

// Stellt die Lenkung direkt auf den bekannten Mittelpunkt (0 Grad) zurück.
// Anders als steer() werden die Fahr-Motoren hier NICHT angehalten (Lenken während der Fahrt möglich).
void steerStraight() {
  steeringAngle = 0;
  steeringMotor.moveTo(steeringAngle, STEERING_SPEED_RPM);
  waitForSteering();
}

// =====================================================================================
//  Greifer
// =====================================================================================

// Greifer öffnen/schließen: Motor für eine feste Zeit laufen lassen (siehe GRIPPER_ACTUATE_MS).
/*void openGripper() {
  gripper.run(-GRIPPER_MOTOR_SPEED);
  delayWithMotorUpdate(GRIPPER_ACTUATE_MS);
  gripper.stop();
}

void closeGripper() {
  gripper.run(GRIPPER_MOTOR_SPEED);
  delayWithMotorUpdate(GRIPPER_ACTUATE_MS);
  gripper.stop();
}*/
