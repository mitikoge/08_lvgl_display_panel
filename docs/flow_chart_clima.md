# Flow chart logica clima

Questo schema rappresenta il ciclo principale del display: lettura sensori,
decisione automatica/manuale, comando serrande e consenso macchina.

## Versione grafica pronta

Apri direttamente il file [flow_chart_clima.svg](flow_chart_clima.svg).
Non richiede estensioni Mermaid e puo essere visualizzato o stampato come immagine.

![Flow chart controllo clima](flow_chart_clima.svg)

## Versione Mermaid modificabile

```mermaid
graph TD
    START([INIZIO])
    SETUP[SETUP SISTEMA - Display, WiFi, Sensori, RS485, UI]
    LOOP((CICLO PRINCIPALE))

    READ_TEMP[Leggi temperature DS18B20]
    MODE{Modo impianto?}

    OFF[Impianto OFF - Chiudi tutte le serrande]

    ZONE_LOOP[Controlla ogni stanza]
    MANUAL{Stanza in manuale?}

    MAN_OPEN{Comando manuale APRI?}
    SET_OPEN[Stato serranda = APERTA]
    SET_CLOSED[Stato serranda = CHIUSA]

    AUTO_MODE[Modo AUTO]
    SEASON{Estate o Inverno?}

    COOL_CHECK{Estate: Temp maggiore del setpoint?}
    HEAT_CHECK{Inverno: Temp minore del setpoint?}

    DAMPER_OPEN[Richiedi serranda APERTA]
    DAMPER_CLOSED[Richiedi serranda CHIUSA]

    RELAY_CHANGE{Stato serranda cambiato?}
    MOTOR_OPEN[Attiva rele APRI per 7 secondi]
    MOTOR_CLOSE[Attiva rele CHIUDI per 7 secondi]
    MOTOR_OFF[Spegni rele APRI e CHIUDI]

    MACHINE_CHECK{Almeno una serranda aperta?}
    MACHINE_ON[R7 consenso macchina ON temporizzato]
    MACHINE_OFF[R7 consenso macchina OFF]

    UI_WEB[Aggiorna display<br/>e pagina web]
    WATCHDOG[Reset watchdog software]

    START --> SETUP --> LOOP
    LOOP --> READ_TEMP --> MODE

    MODE -->|OFF| OFF --> MOTOR_OFF --> MACHINE_OFF --> UI_WEB
    MODE -->|Estate/Inverno| ZONE_LOOP

    ZONE_LOOP --> MANUAL
    MANUAL -->|SI| MAN_OPEN
    MAN_OPEN -->|SI| SET_OPEN
    MAN_OPEN -->|NO| SET_CLOSED

    MANUAL -->|NO| AUTO_MODE --> SEASON
    SEASON -->|Estate| COOL_CHECK
    SEASON -->|Inverno| HEAT_CHECK

    COOL_CHECK -->|SI| DAMPER_OPEN
    COOL_CHECK -->|NO| DAMPER_CLOSED

    HEAT_CHECK -->|SI| DAMPER_OPEN
    HEAT_CHECK -->|NO| DAMPER_CLOSED

    SET_OPEN --> RELAY_CHANGE
    SET_CLOSED --> RELAY_CHANGE
    DAMPER_OPEN --> RELAY_CHANGE
    DAMPER_CLOSED --> RELAY_CHANGE

    RELAY_CHANGE -->|APERTA| MOTOR_OPEN
    RELAY_CHANGE -->|CHIUSA| MOTOR_CLOSE
    RELAY_CHANGE -->|NO| MOTOR_OFF

    MOTOR_OPEN --> MOTOR_OFF
    MOTOR_CLOSE --> MOTOR_OFF
    MOTOR_OFF --> MACHINE_CHECK

    MACHINE_CHECK -->|SI| MACHINE_ON
    MACHINE_CHECK -->|NO| MACHINE_OFF

    MACHINE_ON --> UI_WEB
    MACHINE_OFF --> UI_WEB
    UI_WEB --> WATCHDOG --> LOOP
```

## Lettura rapida dello schema

1. Il sistema parte e inizializza display, WiFi, sensori, RS485 e grafica.
2. Nel ciclo principale legge sempre le temperature delle tre stanze.
3. Se l'impianto e OFF, chiude tutto e toglie il consenso macchina.
4. Se l'impianto e in Estate o Inverno, controlla ogni stanza.
5. In manuale segue il comando APRI/CHIUDI dell'utente.
6. In automatico confronta temperatura e setpoint.
7. Quando una serranda cambia stato, alimenta il motore solo per 7 secondi.
8. Se almeno una serranda e aperta, tiene attivo il consenso macchina R7.
9. R7 e temporizzato: se il display smette di comunicare, cade da solo.
10. Il display aggiorna UI/web, resetta il watchdog e ripete il ciclo.
