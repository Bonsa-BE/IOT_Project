# IoT Gasmeetmodule & Webdashboard (Milvus Consulting)

Dit project breidt de bestaande gasmeetopstelling van Milvus Consulting uit tot een modulair IoT-systeem voor metingen in veestallen. Het systeem leest zowel bestaande gasanalysatoren ($\text{NH}_3$ en $\text{CO}_2$) als nieuwe omgevingssensoren uit, buffert de metingen lokaal op een microSD-kaart en verstuurt deze draadloos via **NB-IoT** (MQTT) naar een centrale backend met webdashboard.

---

## Hardware & PCB-ontwerp

De kern van het prototype is een eigen ontworpen printplaat rond de **STM32F401RE** microcontroller, voorzien van:
* **Sensoren & Interfaces:** Twee RS-232-kanalen (via een externe MAX3232-module) voor de Vaisala GMP343 ($\text{CO}_2$) en Axetris LGD ($\text{NH}_3$), I²C voor de Sensirion SHT45 (temperatuur/luchtvochtigheid) en SFM4100 (gasdebiet), en SPI voor lokale databuffering op een microSD-kaart.
* **Connectiviteit:** Een MikroElektronika NB-IoT 2 Click-module (Quectel BC66) voor mobiele datatransmissie in agrarische gebieden.
* **Voeding:** Een 24V-ingang met parallelle buck-converters (12V en 5V), een 3.3V-regelaar en een 18650 Li-Ion back-upbatterij met laad- en boostcircuit.

De bijbehorende pinout-, klok- en randapparatuurinstellingen zijn vastgelegd in de STM32CubeMX-configuratie.

## Firmware & Software

De software-architectuur is opgebouwd uit losse test- en deelmodules voor de individuele componenten en het geïntegreerde eindsysteem:
* **Embedded Firmware (C++):** `main.cpp` stuurt de meetcyclus aan, ondersteund door specifieke sensorparsers (`gmp343.h`, `axetris_nh3.h`) en buffering bij netwerkuitval.
* **Backend & Dashboard (Python & Web):** `mqtt_server.py` ontvangt de JSON-metingen via EMQX Cloud en voorkomt dat metingen dubbel worden opgeslagen op basis van unieke meet-ID's in SQLite (`measurement_store.py`). `secure_dashboard.py` en `index.html` verzorgen de beveiligde webinterface voor datavisualisatie, CSV-export en configuratie op afstand.

---

## Huidige status & Vervolgstappen

* **Geverifieerd:** Seriële uitlezing van $\text{CO}_2$-waarden en binaire $\text{NH}_3$-berichten, data verzenden over NB-IoT en MQTT naar een dummy MQTT server, dummy-sessiecontrole op het dashboard, dummy voorkomen van dubbele metingen en configuratie via de simulator.
* **Aandachtspunt:** De USB-verbinding op de huidige PCB functioneert momenteel niet, wat het debuggen en het rechtstreeks uitlezen van sensorwaarden moeilijk maakt. De MQTT verbinding op de PCB werkt niet, maar wel op een Nucleo devkit.
* **Volgende stappen:** Uitvoeren van een volledige duurtest via NB-IoT met een tijdelijke netwerkonderbreking (inclusief ontvangstbevestiging naar het toestel) en het onderbrengen van de webserver op permanente hosting. Een volledige integratie van alle code.
