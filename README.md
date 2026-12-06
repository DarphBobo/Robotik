# Flaschenräumer (Makeblock MegaPi)

Das Fahrzeug sucht im Spielfeld Flaschen und schiebt sie mit zwei Blecharmen pflugartig über die Grenzlinie nach draußen. Der Sketch liegt in [`01_first_tryouts/01_first_tryouts.ino`](01_first_tryouts/01_first_tryouts.ino).

## Hardware

| Bauteil | Anschluss | Hinweis |
|---|---|---|
| Fahrmotoren (Encoder) | SLOT2, SLOT3 | spiegelverkehrt eingebaut, `driveMotorB` bekommt das umgekehrte Vorzeichen |
| Lenkmotor (Encoder, positionsgeregelt) | SLOT1 | Einschaltposition = Mitte (0°) |
| Liniensensor | PORT_5 | S1 = links, S2 = rechts |
| Ultraschallsensor | PORT_6 | fest nach vorne, liefert ohne Echo 400 cm (Höchstwert) |
| Blecharme | vorne | kein Motor, die Flasche wird geschoben |

**Vor dem Start die Räder gerade ausrichten.** Die Lenkposition beim Einschalten gilt als Mittelstellung.

## Überblick: drei Modi

`loop()` wartet 200 ms und ruft dann je nach Modus eine Funktion auf.

| Modus | Funktion | Was passiert |
|---|---|---|
| `MODE_FIND_BOUNDARY` | `findBoundary()` | Start: geradeaus fahren, bis beide Liniensensoren die Grenzlinie sehen |
| `MODE_HUNT` | `huntBottle()` | Mit dem Ultraschall suchen, Flasche anfahren, Grenzlinie meiden |
| `MODE_PUSH` | `pushBottleOverLine()` | Flasche zwischen den Armen geradeaus über die Linie schieben |

```mermaid
flowchart LR
    S((Start)) -->|"setup()"| F["Start<br/>MODE_FIND_BOUNDARY"]
    F -->|"Linie frontal,<br/>Dreipunktwende"| H["Flaschenjagd<br/>MODE_HUNT"]
    H -->|"Flasche zwischen den Armen<br/>(unter 7 cm)"| P["Rausschieben<br/>MODE_PUSH"]
    P -->|"Grenzlinie erreicht,<br/>Drehung ca. 90° rechts"| H
    H -->|"Suchdrehung oder<br/>Linie meiden"| H
```

## Zeitverhalten: Manöver laufen am Stück durch

Ein Durchlauf von `loop()` wartet zuerst 200 ms und macht dann genau einen Schritt im aktuellen Modus. Meist ist dieser Schritt kurz: Lenkung gerade stellen, Fahrbefehl setzen, fertig. Die Fahrmotoren laufen danach weiter, bis der nächste Durchlauf etwas anderes befiehlt.

Manöver wie die Dreipunktwende oder das Zurücksetzen von der Linie sind dagegen **atomar**: Sie laufen innerhalb eines einzigen Durchlaufs vollständig ab und blockieren so lange. Der 200-ms-Takt zählt erst danach weiter. Ein Durchlauf dauert also 200 ms plus die Dauer des Manövers.

| Manöver | Dauer | Sensoren währenddessen |
|---|---|---|
| `steerTo()` / `steerStraight()` | bis Ziel, max. 2000 ms | keine |
| `backAwayFromLine()` | 1250 ms + Lenken | keine |
| `threePointTurn()` an der Linie | 3500 + 3500 ms + Lenken | keine |
| `threePointTurn()` nach dem Schieben | 5000 + 2000 ms + Lenken | keine |
| `threePointTurnUntilBottleSeen()` | bis 2200 + 2500 ms (×1,3) | Ultraschall alle 50 ms, bricht bei Flasche ab |

### Warum der Takt dabei ignoriert wird

- **Ein halbes Manöver ist schlechter als keins.** Würde die Wende nach 200 ms unterbrochen, stünde das Fahrzeug mit vollem Einschlag schräg im Feld, und der nächste Durchlauf wüsste nicht, wo es weitermachen soll.
- **Die Linie würde sofort wieder auslösen.** Direkt nach dem Ausweichen stehen die Sensoren oft noch auf oder neben der Linie. Würde während des Zurücksetzens gelesen, finge das Ausweichen immer wieder von vorne an.
- **Gelenkt wird nur im Stand.** `steerTo()` hält die Motoren an und wartet, bis der Encoder den Winkel erreicht hat. Erst dann darf weitergefahren werden. Diese Reihenfolge muss ohne Unterbrechung ablaufen.
- **Der Code bleibt einfach.** Ein Manöver ist eine Funktion, die man von oben nach unten liest. Ohne Blockieren bräuchte jedes Manöver eigene Unterzustände und Zeitstempel.

> „Atomar“ heißt hier: Die Programmlogik unterbricht das Manöver nicht. Im Hintergrund läuft trotzdem einiges weiter. Die Encoder-Interrupts zählen Impulse, und `waitWithMotorUpdate()` ruft ständig die PID-Regelung der Motoren auf. Die Kehrseite: Während eines Manövers wird der Liniensensor nicht gelesen. Ist eine Wende zu lang eingestellt, kann das Fahrzeug dabei über die Grenzlinie fahren.

## So liest du die Sequenzdiagramme

Jede Spalte ist ein Beteiligter: eine Funktion, ein Sensor oder ein Motor. Pfeile von oben nach unten zeigen die Reihenfolge der Aufrufe. Gestrichelte Pfeile sind Antworten, zum Beispiel ein Messwert.

| Block | Bedeutung | Entspricht im Code |
|---|---|---|
| `alt` / `else` | Alternativen: Genau einer der Zweige läuft, je nach Bedingung im Titel. | `if / else if / else` oder `switch` |
| `opt` | Optional: Läuft nur, wenn die Bedingung zutrifft. Es gibt keinen anderen Zweig. | `if` ohne `else` |
| `loop` | Wiederholung, so oft wie im Titel angegeben. | `loop()`, `while` |
| `Note` | Erklärung, die sich über mehrere Spalten spannt. | Kommentar |

## Start und erste Grenzlinie (`MODE_FIND_BOUNDARY`)

```mermaid
sequenceDiagram
    autonumber
    participant L as loop()
    participant F as findBoundary()
    participant A as avoidBoundaryLine()
    participant LF as Liniensensor
    participant LK as Lenkung
    participant M as Fahrmotoren
    Note over L,M: setup() stellt die Lenkung auf 0°
    loop alle 200 ms
        L->>F: findBoundary()
        F->>A: avoidBoundaryLine()
        A->>LF: readSensors()
        alt links und rechts keine Linie
            LF-->>A: links und rechts keine Linie
            A-->>F: false
            F->>LK: steerStraight()
            F->>M: driveForward()
        else links und rechts Linie (frontal)
            LF-->>A: links und rechts Linie
            Note over A,M: threePointTurn(3500, 3500)
            A->>LK: voll links (+360°)
            A->>M: rückwärts 3500 ms
            A->>LK: voll rechts (−360°)
            A->>M: vorwärts 3500 ms
            A->>A: mode = MODE_HUNT
            A-->>F: true
        end
    end
```

## Grenzlinie meiden (`MODE_FIND_BOUNDARY` und `MODE_HUNT`)

Solange keine Flasche geschoben wird, hat die Linie Vorrang. `findBoundary()` und `huntBottle()` rufen deshalb als Erstes `avoidBoundaryLine()` auf. Gibt sie `true` zurück, wurde ausgewichen und der Durchlauf endet.

### Was `readSensors()` zurückgibt

Der Liniensensor hat zwei Lichtsensoren nebeneinander: **S1** links, **S2** rechts. **IN** heißt, der Sensor steht über der schwarzen Linie. **OUT** heißt, er sieht hellen Boden. Im Code stehen dafür die lesbaren Namen `LINE_BOTH_SIDES`, `LINE_LEFT_ONLY`, `LINE_RIGHT_ONLY` und `LINE_NONE`, die auf diese Konstanten aus der Makeblock-Bibliothek (`MeLineFollower.h`) verweisen.

| Bibliothek | Im Code | Wert | Links (S1) | Rechts (S2) | Bedeutung fürs Fahrzeug |
|---|---|---|---|---|---|
| `S1_IN_S2_IN` | `LINE_BOTH_SIDES` | 0 | Linie | Linie | Frontal auf der Grenzlinie |
| `S1_IN_S2_OUT` | `LINE_LEFT_ONLY` | 1 | Linie | Boden | Linie auf der linken Seite |
| `S1_OUT_S2_IN` | `LINE_RIGHT_ONLY` | 2 | Boden | Linie | Linie auf der rechten Seite |
| `S1_OUT_S2_OUT` | `LINE_NONE` | 3 | Boden | Boden | Keine Linie, freies Feld |

Die Bibliothek setzt den Wert als `(S1 << 1) | S2` zusammen. Ein Sensor liefert 1 bei hellem Boden und 0 über der schwarzen Linie.

```mermaid
sequenceDiagram
    participant C as findBoundary() / huntBottle()
    participant S as avoidBoundaryLine()
    participant LF as Liniensensor
    participant LK as Lenkung
    participant M as Fahrmotoren
    C->>S: avoidBoundaryLine()
    S->>LF: readSensors()
    alt nur links Linie erkannt
        Note over S,M: backAwayFromLine(+300)
        S->>LK: steerTo(+300°)
        S->>M: rückwärts 1250 ms
        S->>LK: steerStraight()
        S->>M: driveForwardHalf()
        S-->>C: true
    else nur rechts Linie erkannt
        Note over S,M: backAwayFromLine(−300)
        S->>LK: steerTo(−300°)
        S->>M: rückwärts 1250 ms
        S->>LK: steerStraight()
        S->>M: driveForwardHalf()
        S-->>C: true
    else links und rechts Linie (frontal)
        S->>S: threePointTurn(3500, 3500), mode = MODE_HUNT
        S-->>C: true
    else links und rechts keine Linie
        S-->>C: false, Aufrufer macht normal weiter
    end
```

- Zurücksetzen mit Links-Einschlag schwenkt die Front nach rechts, also weg von einer Linie auf der linken Seite.
- `steerTo()` lenkt nur im Stand und hält die Fahrmotoren dafür an. `steerStraight()` lenkt auch während der Fahrt.

## Flaschenjagd (`MODE_HUNT`)

`huntBottle()` misst einmal pro Durchlauf. Der Sensor zeigt fest nach vorne. Ohne Echo, also bei nichts in Reichweite oder einer Flasche unter ca. 3 cm, liefert `distanceCm()` den Höchstwert 400 cm. Im Diagramm steht dafür „kein Echo“.

```mermaid
sequenceDiagram
    participant H as huntBottle()
    participant US as Ultraschall
    participant LK as Lenkung
    participant M as Fahrmotoren
    H->>H: avoidBoundaryLine(), bei Linie endet der Durchlauf hier
    H->>US: distanceCm()
    alt unter 7 cm (isBottleAtArms)
        US-->>H: Flasche zwischen den Armen
        H->>H: failedSearchTurns = 0, mode = MODE_PUSH
    else unter 35 cm (isBottleInSight)
        US-->>H: Flasche in Sicht
        H->>H: failedSearchTurns = 0
        H->>LK: steerStraight()
        H->>M: driveForward()
    else nichts in Sicht
        US-->>H: kein Echo, nichts im Messbereich
        Note over H,M: searchForBottle() mit threePointTurnUntilBottleSeen(2200, 2500), nach 5 erfolglosen Drehungen ×1,3
        H->>LK: voll links
        H->>M: rückwärts
        loop alle 50 ms
            H->>US: distanceCm()
        end
        H->>LK: voll rechts
        H->>M: vorwärts
        loop alle 50 ms
            H->>US: distanceCm()
        end
        opt Flasche unter 35 cm während der Drehung
            H->>M: sofort stoppen
            H->>LK: steerStraight()
            Note over H,M: nächster Durchlauf fährt geradeaus darauf zu
        end
    end
```

- Das Messen während der Suchdrehung übernimmt `waitUntilBottleSeen()`. Bei einem Treffer meldet `threePointTurnUntilBottleSeen()` `true` zurück.
- Eine Dreipunktwende besteht aus `startBackwardFullLeft()` (die Front schwenkt nach rechts) und `startForwardFullRight()`. Danach zeigt das Fahrzeug weiter nach rechts.
- `failedSearchTurns` zählt Suchdrehungen ohne Fund. Sobald eine Flasche in Sicht ist, steht der Zähler wieder auf 0.

## Flasche rausschieben (`MODE_PUSH`)

In diesem Modus wird die Grenzlinie absichtlich überfahren. `pushBottleOverLine()` fährt geradeaus, bis einer der beiden Liniensensoren anschlägt.

```mermaid
sequenceDiagram
    participant L as loop()
    participant P as pushBottleOverLine()
    participant LF as Liniensensor
    participant LK as Lenkung
    participant M as Fahrmotoren
    loop alle 200 ms
        L->>P: pushBottleOverLine()
        P->>LF: readSensors()
        alt links und rechts keine Linie
            LF-->>P: links und rechts keine Linie
            P->>LK: steerStraight()
            P->>M: driveForward(), Flasche wird geschoben
        else ein oder beide Sensoren auf der Linie
            LF-->>P: Grenzlinie erreicht
            Note over P,M: threePointTurn(AFTER_PUSH_TURN_*), ohne Flaschen-Scan
            P->>LK: voll links
            P->>M: rückwärts 5000 ms
            P->>LK: voll rechts
            P->>M: vorwärts 2000 ms
            P->>M: stopDriveMotors()
            P->>LK: steerStraight()
            P->>P: mode = MODE_HUNT
        end
    end
```

Die Drehung nach dem Rausschieben misst bewusst nicht mit dem Ultraschall. Die gerade rausgeschobene Flasche steht noch direkt vor dem Sensor und würde sofort wieder erkannt.

## Konstanten zum Kalibrieren

| Konstante | Wert | Wirkung |
|---|---|---|
| `LOOP_INTERVAL_MS` | 200 ms | Takt von `loop()` |
| `DRIVE_SPEED_RPM` | 15 U/min | Fahrgeschwindigkeit an der Abtriebswelle |
| `BOTTLE_DETECT_CM` | 35 cm | Ab hier gilt ein Objekt als Flasche |
| `BOTTLE_CONTACT_CM` | 7 cm | Flasche liegt zwischen den Armen |
| `BOTTLE_SCAN_INTERVAL_MS` | 50 ms | Messtakt während der Suchdrehung |
| `SEARCH_TURN_BACKWARD_MS` / `SEARCH_TURN_FORWARD_MS` | 2200 / 2500 ms | Suchdrehung rückwärts / vorwärts |
| `SEARCH_TURNS_BEFORE_WIDENING` | 5 | Erfolglose Suchdrehungen, bevor weiter gedreht wird |
| `SEARCH_TURN_WIDE_FACTOR` | 1,3 | Faktor für die größeren Suchdrehungen |
| `AFTER_PUSH_TURN_BACKWARD_MS` / `AFTER_PUSH_TURN_FORWARD_MS` | 5000 / 2000 ms | Drehung um ca. 90° rechts nach dem Rausschieben |
| `BOUNDARY_TURN_BACKWARD_MS` / `BOUNDARY_TURN_FORWARD_MS` | 3500 / 3500 ms | Dreipunktwende bei frontaler Linie |
| `LINE_BACK_AWAY_MS` | 1250 ms | Zurücksetzen bei einseitigem Linienkontakt |
| `STEERING_CORRECTION_DEG` | 300° | Lenkeinschlag beim Zurücksetzen von der Linie |
| `STEERING_FULL_LOCK_DEG` | 360° | Voller Einschlag (Lenkmotor-Welle, nicht Radwinkel) |
| `STEERING_TIMEOUT_MS` | 2000 ms | Maximale Wartezeit, bis die Lenkung ihr Ziel erreicht |
