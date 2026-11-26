# Schema funzionamento display canalizzato

## Obiettivo

Il display ESP32-P4 gestisce un impianto canalizzato con 3 serrande motorizzate,
3 sonde temperatura DS18B20, una scheda rele RS485 Modbus e una pagina web locale.

L'obiettivo e controllare le stanze in modo automatico o manuale, spegnendo la
macchina quando tutte le serrande sono chiuse e mantenendo una logica di sicurezza
anche in caso di blocco o perdita comunicazione.

## Schema a blocchi

```mermaid
flowchart TD
    A[Display ESP32-P4 Touch] --> B[Interfaccia grafica LVGL]
    A --> C[Logica clima]
    A --> D[Pagina web locale]
    A --> E[Modulo Shelly]
    A --> F[RS485 Modbus]
    A --> G[Sensori DS18B20]

    B --> B1[Pagina CLIMA]
    B --> B2[Pagina RELAY]
    B --> B3[Pagina MODO]
    B --> B4[Pagina TAPP]
    B --> B5[Pagina LUCI]
    B --> B6[Pagina WEB]

    G --> G1[Camera]
    G --> G2[Sala]
    G --> G3[Open-space]

    C --> C1[Setpoint stanza]
    C --> C2[Modo Estate/Inverno/OFF]
    C --> C3[Automatico o manuale]
    C --> C4[Richiesta apertura/chiusura serranda]

    F --> R[Scheda rele RS485 8 uscite]
    R --> R1[R1 Camera APRI]
    R --> R2[R2 Camera CHIUDI]
    R --> R3[R3 Sala APRI]
    R --> R4[R4 Sala CHIUDI]
    R --> R5[R5 Open-space APRI]
    R --> R6[R6 Open-space CHIUDI]
    R --> R7[R7 Consenso macchina]
    R --> R8[R8 Libero]

    E --> S1[Shelly tapparelle]
    E --> S2[Shelly dimmer]
    E --> S3[Shelly luci ON/OFF]

    D --> W1[Controllo da cellulare]
    D --> W2[Stato temperature]
    D --> W3[Stato serrande]
    D --> W4[Comandi clima]
```

## Flusso principale

1. Il display legge le temperature dai 3 sensori DS18B20.
2. La logica clima confronta temperatura reale e setpoint di ogni stanza.
3. In modo automatico decide se la serranda deve aprire o chiudere.
4. In modo manuale segue il comando dato dal display o dalla pagina web.
5. La scheda RS485 riceve i comandi rele.
6. I rele APRI/CHIUDI delle serrande restano attivi solo per il tempo di corsa.
7. Se almeno una serranda e aperta, il consenso macchina R7 viene mantenuto attivo.
8. Se tutte le serrande sono chiuse, il consenso macchina viene tolto.

## Logica serrande

Ogni stanza ha due rele:

| Stanza | Rele apertura | Rele chiusura |
| --- | --- | --- |
| Camera | R1 | R2 |
| Sala | R3 | R4 |
| Open-space | R5 | R6 |

Quando una serranda cambia stato:

- comando APRI: rele apertura ON per circa 7 secondi;
- comando CHIUDI: rele chiusura ON per circa 7 secondi;
- a fine tempo entrambi i rele tornano OFF;
- lo stato logico resta memorizzato come aperta o chiusa.

Questo evita di lasciare alimentato il motorino anche se la serranda ha il
finecorsa integrato.

## Consenso macchina

Il rele R7 comanda il consenso della macchina canalizzata.

Funzionamento:

- se almeno una serranda e aperta, R7 viene attivato;
- se tutte le serrande sono chiuse, R7 viene spento;
- R7 usa un comando temporizzato fail-safe da 5 secondi;
- il display rinnova periodicamente il comando;
- se display, software o comunicazione RS485 si bloccano, R7 cade da solo.

## Sicurezze implementate

- Watchdog software ESP32: se il programma principale si blocca, la scheda si riavvia.
- Interblocco software APRI/CHIUDI: una serranda non puo ricevere i due versi insieme.
- Ritardo cambio direzione: prima spegne il verso opposto, poi dopo una pausa attiva il nuovo.
- Tempo massimo motore serranda: i rele APRI/CHIUDI restano ON solo per circa 7 secondi.
- Consenso macchina fail-safe: R7 cade se il display non rinnova il comando.
- Lettura periodica scheda rele: il display interroga lo stato della scheda RS485.
- Interblocco fisico consigliato: collegamento elettrico tra i due rele di ogni serranda.

## Modalita di comando

### Automatico

La stanza segue temperatura e setpoint.

In Estate:

- se la temperatura supera il setpoint, la serranda apre;
- quando la temperatura torna al valore impostato, la serranda chiude.

In Inverno:

- la logica viene invertita;
- la serranda apre quando la stanza richiede caldo.

### Manuale

L'utente puo forzare:

- APRI;
- CHIUDI;
- AUTO.

Il modo manuale serve per prove, manutenzione o esigenze momentanee.

## Web locale

Il display crea una pagina web accessibile dalla rete WiFi locale.

La pagina permette di:

- vedere le temperature;
- vedere lo stato delle stanze;
- cambiare modo impianto;
- comandare le serrande;
- predisporre comandi Shelly.

## Shelly

La parte Shelly e predisposta per:

- tapparelle;
- luci dimmerabili;
- luci ON/OFF.

Quando saranno installati gli Shelly reali con IP fisso, bastera inserire gli IP
nel codice o, in futuro, in una pagina installatore.

## Riassunto cliente

Il display non e solo un comando touch: e una centralina completa che legge le
temperature, decide quali stanze richiedono aria, comanda le serrande, protegge
la macchina, offre controllo web locale e prepara l'integrazione con tapparelle
e luci Shelly.
