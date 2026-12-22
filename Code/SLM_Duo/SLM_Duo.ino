#include <Arduino.h>
#include <util/atomic.h>

// ============================================================
// PINBELEGUNG
// ============================================================

// Kehrschleife 1
#define SENSE_1   PIN_PA2
#define K1_CMD_1  PIN_PB1
#define K2_CMD_1  PIN_PB0
#define K3_CMD_1  PIN_PA1

// Kehrschleife 2
#define SENSE_2   PIN_PA6
#define K1_CMD_2  PIN_PA7
#define K2_CMD_2  PIN_PB3
#define K3_CMD_2  PIN_PB2

// PA0 = UPDI
// PA3, PA4, PA5 = Reserve

// ============================================================
// ZEITPARAMETER (MIKROSEKUNDEN)
// ============================================================

constexpr uint32_t STARTUP_US        = 100000UL; // 100 ms
constexpr uint32_t DETECT_US         =   1500UL; // 1,5 ms
constexpr uint32_t MAX_SIGNAL_GAP_US =   1000UL; // 1 ms
constexpr uint32_t RELAY_ON_US       =  25000UL; // 25 ms
constexpr uint32_t RELAY_OFF_US      =  35000UL; // 35 ms
constexpr uint32_t REARM_US          =  20000UL; // 20 ms

// ============================================================
// KLASSE KEHRSCHLEIFE
// ============================================================

class Kehrschleife {

public:

  Kehrschleife(uint8_t sense,
               uint8_t k1,
               uint8_t k2,
               uint8_t k3)
      : sense_(sense),
        k1_(k1),
        k2_(k2),
        k3_(k3) {}

  // ----------------------------------------------------------
  // Initialisierung
  // ----------------------------------------------------------

  void begin() {

    // Relais beim Einschalten deaktivieren
    digitalWrite(k1_, LOW);
    digitalWrite(k2_, LOW);
    digitalWrite(k3_, LOW);

    pinMode(k1_, OUTPUT);
    pinMode(k2_, OUTPUT);
    pinMode(k3_, OUTPUT);

    // Externer Pull-up am TLP290 vorhanden
    pinMode(sense_, INPUT);

    state_ = STARTUP;
    stageSince_ = micros();
  }

  // ----------------------------------------------------------
  // Interrupt
  // ----------------------------------------------------------

  void senseInterrupt() {

    // Nur Ereignis speichern.
    // Keine Relais innerhalb des Interrupts schalten.
    edge_ = 1;
  }

  // ----------------------------------------------------------
  // Zustandsautomat
  // ----------------------------------------------------------

  void tick(uint32_t now) {

    uint8_t event;

    // Interrupt-Ereignis atomar abholen
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      event = edge_;
      edge_ = 0;
    }

    // TLP290:
    // HIGH = kein Sensorsignal
    // LOW  = Sensorsignal erkannt

    const bool active =
        (event != 0) ||
        (digitalRead(sense_) == LOW);

    switch (state_) {

      // ======================================================
      // EINSCHALTPHASE
      // ======================================================

      case STARTUP:

        if (elapsed(now, stageSince_, STARTUP_US)) {

          candidate_ = false;
          state_ = READY;
        }

        break;

      // ======================================================
      // SENSORÜBERWACHUNG
      // ======================================================

      case READY:

        // Abgebrochene oder zu kurze Signale verwerfen
        if (candidate_ &&
            elapsed(now, lastEvidence_,
                    MAX_SIGNAL_GAP_US)) {

          candidate_ = false;
        }

        if (active) {

          // Beginn eines neuen Sensorsignals
          if (!candidate_) {

            candidate_ = true;
            firstEvidence_ = now;
          }

          lastEvidence_ = now;

          // Sensorsignal ausreichend lange erkannt?
          if (elapsed(now, firstEvidence_, DETECT_US)) {

            // Neue Polarität bestimmen
            target_ = !reversed_;

            // Hauptrelais K1 umschalten
            setRelay(k1_, target_);

            stageSince_ = now;
            candidate_ = false;

            state_ = WAIT_POLARITY;
          }
        }

        break;

      // ======================================================
      // WARTEN AUF HAUPTRELAIS K1
      // ======================================================

      case WAIT_POLARITY:

        if (elapsed(now, stageSince_, relayWait())) {

          // Bisher überwachtes Sensorgleis mit DCC versorgen
          //
          // Zustand A -> B: K2 einschalten
          // Zustand B -> A: K3 ausschalten

          if (target_) {
            setRelay(k2_, true);
          } else {
            setRelay(k3_, false);
          }

          stageSince_ = now;
          state_ = WAIT_OLD_SENSOR;
        }

        break;

      // ======================================================
      // WARTEN AUF BISHERIGES SENSORRELAIS
      // ======================================================

      case WAIT_OLD_SENSOR:

        if (elapsed(now, stageSince_, relayWait())) {

          // Anderes Sensorgleis mit Optokoppler verbinden
          //
          // Zustand A -> B: K3 einschalten
          // Zustand B -> A: K2 ausschalten

          if (target_) {
            setRelay(k3_, true);
          } else {
            setRelay(k2_, false);
          }

          stageSince_ = now;
          state_ = WAIT_NEW_SENSOR;
        }

        break;

      // ======================================================
      // WARTEN AUF NEUES SENSORRELAIS
      // ======================================================

      case WAIT_NEW_SENSOR:

        if (elapsed(now, stageSince_, relayWait())) {

          // Umschaltung abgeschlossen
          reversed_ = target_;

          quietSince_ = now;
          state_ = REARM;
        }

        break;

      // ======================================================
      // SPERRZEIT / SENSORFREIGABE
      // ======================================================

      case REARM:

        if (active) {

          // Solange ein Signal vorhanden ist,
          // keine erneute Umschaltung erlauben.

          quietSince_ = now;

        } else if (elapsed(now, quietSince_, REARM_US)) {

          candidate_ = false;

          // Kehrschleife wieder betriebsbereit
          state_ = READY;
        }

        break;
    }
  }

private:

  // ----------------------------------------------------------
  // Zustände
  // ----------------------------------------------------------

  enum State : uint8_t {

    STARTUP,
    READY,
    WAIT_POLARITY,
    WAIT_OLD_SENSOR,
    WAIT_NEW_SENSOR,
    REARM
  };

  // ----------------------------------------------------------
  // Pinbelegung
  // ----------------------------------------------------------

  const uint8_t sense_;
  const uint8_t k1_;
  const uint8_t k2_;
  const uint8_t k3_;

  // ----------------------------------------------------------
  // Statusvariablen
  // ----------------------------------------------------------

  volatile uint8_t edge_ = 0;

  State state_ = STARTUP;

  bool reversed_  = false;
  bool target_    = false;
  bool candidate_ = false;

  uint32_t stageSince_    = 0;
  uint32_t quietSince_    = 0;
  uint32_t firstEvidence_ = 0;
  uint32_t lastEvidence_  = 0;

  // ----------------------------------------------------------
  // Zeitvergleich (überlaufsicher)
  // ----------------------------------------------------------

  static bool elapsed(uint32_t now,
                      uint32_t since,
                      uint32_t duration) {

    return uint32_t(now - since) >= duration;
  }

  // ----------------------------------------------------------
  // Relais schalten
  // ----------------------------------------------------------

  static void setRelay(uint8_t pin, bool on) {

    digitalWrite(pin, on ? HIGH : LOW);
  }

  // ----------------------------------------------------------
  // Wartezeit abhängig von Schaltrichtung
  // ----------------------------------------------------------

  uint32_t relayWait() const {

    return target_ ? RELAY_ON_US : RELAY_OFF_US;
  }
};

// ============================================================
// INSTANZEN DER BEIDEN KEHRSCHLEIFEN
// ============================================================

Kehrschleife loop1(
    SENSE_1,
    K1_CMD_1,
    K2_CMD_1,
    K3_CMD_1
);

Kehrschleife loop2(
    SENSE_2,
    K1_CMD_2,
    K2_CMD_2,
    K3_CMD_2
);

// ============================================================
// INTERRUPT-ROUTINEN
// ============================================================

void isrSense1() {

  loop1.senseInterrupt();
}

void isrSense2() {

  loop2.senseInterrupt();
}

// ============================================================
// SETUP
// ============================================================

void setup() {

  loop1.begin();
  loop2.begin();

  attachInterrupt(
      digitalPinToInterrupt(SENSE_1),
      isrSense1,
      FALLING
  );

  attachInterrupt(
      digitalPinToInterrupt(SENSE_2),
      isrSense2,
      FALLING
  );
}

// ============================================================
// HAUPTPROGRAMM
// ============================================================

void loop() {

  const uint32_t now = micros();

  loop1.tick(now);
  loop2.tick(now);
}