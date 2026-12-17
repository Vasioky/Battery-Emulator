# RS485 ↔ WiFi bridge: Deye SUN-xxK-SG01HP3 ↔ contor CHINT DTSU666

Contorul trifazat CHINT DTSU666 se montează la punctul de racord, la ~30 m de invertor, fără
cablu RS485 până acolo. Două plăci identice **ESP-01 + MAX485** înlocuiesc cablul:

```
 Deye  "Meter" RJ45                                                        CHINT DTSU666
 pin1 B / pin2 A / pin3 GND                                                pin 24 A / pin 25 B
        │                                                                        │
        │ RS485 (cablu scurt)                                RS485 (cablu scurt) │
 ┌──────┴────────────┐                                       ┌───────────────────┴┐
 │ MAX485 + ESP-01   │      ~~~~~  WiFi (ESP-NOW)  ~~~~~      │ ESP-01 + MAX485    │
 │ "inverter_side"   │  <---------------------------------->  │ "meter_side"       │
 │ (pare contor)     │            ~30 m, fără router         │ (citește contorul) │
 └───────────────────┘                                       └────────────────────┘
```

Conexiunea fizică a contorului (tensiuni pe 3/6/9/10, CT-uri pe 13/14, 16/17, 19/21) rămâne cea
din manualul Deye (pag. 19, „3.6.1 Meter Connection”). Se schimbă doar firul RS485 (24/25), care
acum ajunge la ESP-ul de lângă contor și nu mai merge până la invertor.

---

## 1. Cum funcționează

Invertorul e **master Modbus RTU** și întreabă contorul (slave, adresa 1) de câteva ori pe secundă.
Un transfer naiv prin WiFi ar adăuga întârziere la fiecare întrebare, așa că firmware-ul lucrează cu un
**cache care se învață singur** și nu depinde de lista de registre a contorului:

1. **inverter_side** primește cererea de la Deye și o trimite prin radio către meter_side.
2. **meter_side** *învață* cererea și apoi întreabă contorul real cu ea **continuu, în buclă**, cât de repede
   permite magistrala (~10 cereri/s la 9600 baud).
3. Fiecare răspuns bun al contorului este trimis imediat înapoi la **inverter_side**, care îl ține în cache.
4. La următoarea cerere identică de la Deye, **inverter_side răspunde instantaneu din cache**. Răspunsul
   are de obicei sub 0,5 s vechime.
5. La prima cerere (cache gol) inverter_side așteaptă răspunsul live, cel mult `SYNC_WAIT_MS` (250 ms).

**Siguranță:** un răspuns din cache este folosit doar dacă e mai nou de `CACHE_MAX_AGE_MS` (2 s).
Dacă legătura radio cade, invertorul **nu primește date vechi**: nu mai primește răspuns deloc și
vede contorul ca deconectat, exact ca la un cablu rupt.

Scrierile (funcțiile Modbus 5, 6, 15, 16…) nu se pun niciodată în cache: sunt executate o dată pe
contor și răspunsul se întoarce live.

---

## 2. Componente

Pentru **fiecare** din cele două plăci:

| Componentă | Observații |
|---|---|
| ESP-01**S** (1 MB flash) | ESP-01 vechi (512 kB) merge doar cu `board = esp01` și fără update din browser |
| Modul MAX485 (cel albastru, cu 8 pini) | Are deja rezistorul de terminare de 120 Ω (R7, marcat „121”) |
| Regulator 3,3 V **AMS1117-3.3** (sau modul) | ESP-01 trage vârfuri de ~300 mA la emisie |
| Condensatori: 2× 10 µF + 1× 100 nF | La intrarea/ieșirea regulatorului și lângă ESP-01 |
| Rezistori 1 kΩ + 2 kΩ (sau 2,2 kΩ + 3,3 kΩ) | Divizor 5 V → 3,3 V pe RO → RX |
| Rezistor 10 kΩ | EN (CH_PD) la 3,3 V (necesar la ESP-01 vechi; la ESP-01S nu strică) |
| Soclu 2×4 mamă | ESP-01 trebuie să poată fi scos pentru programare (vezi §5) |
| Cutie din **plastic** | Într-o cutie metalică raza WiFi scade drastic |

Alimentare 5 V:

* **Lângă invertor:** orice încărcător USB 5 V / 1 A de calitate.
* **Lângă contor:** sursă 230 V → 5 V **izolată**, de exemplu HLK-PM01 (3 W) într-o cutie închisă,
  sau o sursă pe șină DIN (Mean Well HDR-15-5). Leg-o după o siguranță / un MCB de 2 A.

Pentru programare: un adaptor **USB-TTL de 3,3 V** (CH340/CP2102/FT232) sau un programator „ESP-01 USB”
cu buton/jumper pentru GPIO0.

> ⚠️ Partea de la contor lucrează la 230/400 V. Montajul în tablou se face **fără tensiune**, de o persoană
> calificată.

---

## 3. Schema electrică (identică pe ambele plăci)

> Există și un **PCB gata desenat** pentru aceste conexiuni (placă cu un singur strat, făcută acasă cu laser/CNC), plus o
> **carcasă imprimată 3D**: vezi [hardware/README.md](hardware/README.md). Schema de mai jos e aceeași, plus un
> step-down LM2596 pe placă, deci PCB-ul se alimentează direct cu **12 V**.

### 3.1 ESP-01 ↔ MAX485 ↔ alimentare

| ESP-01 | Se leagă la | Observații |
|---|---|---|
| **VCC** | 3,3 V din AMS1117 | **Nu** de la pinul 3,3 V al adaptorului USB (prea slab) |
| **GND** | GND comun (AMS1117, MAX485, sursa 5 V) | |
| **TX** (GPIO1) | MAX485 **DI** | direct |
| **RX** (GPIO3) | MAX485 **RO** prin divizor | `RO ──[1 kΩ]──┬── RX` și `┴──[2 kΩ]── GND` |
| **GPIO0** | MAX485 **DE** + **RE** (punte între ele) | HIGH = emisie, LOW = recepție |
| **GPIO2** | (opțional) RX-ul unui adaptor USB-TTL | jurnal de depanare, 115200 baud |
| **EN / CH_PD** | 3,3 V prin 10 kΩ | |
| **RST** | 3,3 V prin 10 kΩ (opțional) | |

| MAX485 | Se leagă la |
|---|---|
| VCC | **5 V** |
| GND | GND comun |
| A / B | magistrala RS485 (tabelele de mai jos) |

```
   5V ──┬──────────────────────────── MAX485 VCC
        │
      [AMS1117-3.3]  (10µF IN, 10µF OUT)
        │
  3V3 ──┼── ESP-01 VCC (100nF lângă pin)
        ├──[10k]── ESP-01 EN
        └──[10k]── ESP-01 RST

  ESP-01 TX  (GPIO1) ─────────────────── DI  ┐
  ESP-01 RX  (GPIO3) ──┬──[1k]────────── RO  │ MAX485
                       └──[2k]── GND         │
  ESP-01 GPIO0 ──────────────────┬────── DE  │
                                 └────── RE  ┘
  ESP-01 GPIO2 ──── (opțional) USB-TTL RX pentru jurnal
```

De ce aceste alegeri:

* **ESP-01 nu suportă 5 V** pe intrări. MAX485 e alimentat la 5 V (așa e în specificații), deci RO
  trece printr-un divizor (5 V × 2k/3k ≈ 3,3 V). DI și DE/RE acceptă direct 3,3 V (prag ≥ 2 V).
  *Alternativă:* un modul cu **MAX3485 / SP3485** (3,3 V) se leagă direct, fără divizor.
* **GPIO0 pentru DE/RE**: GPIO0 trebuie să fie HIGH la pornire. Intrarea DE/RE a MAX485 nu îl trage în
  jos, deci ESP-ul pornește normal.
* La alimentare, ESP8266 trimite ~0,1 s mesaje de boot pe TX (la 74880 baud). Ajung pe RS485, dar
  invertorul/contorul le ignoră (CRC greșit). E normal.

### 3.2 Placa de lângă invertor (`inverter_side`) → portul **Meter** al Deye

Pinout din manualul Deye, pag. 52, „Definition of RJ45 Port Pin for Meter”:

| Pin RJ45 | Culoare (cablu T568B) | Semnal Deye | MAX485 |
|---|---|---|---|
| **1** | alb-portocaliu | METER_B | **B** |
| **2** | portocaliu | METER_A | **A** |
| **3** | alb-verde | GND_COM | **GND** |
| 4 / 5 / 6 | albastru / alb-albastru / verde | B / A / GND (dublură) | — |
| 7 / 8 | — | neconectat | — |

Folosește un patch-cord tăiat și verifică culorile cu un tester: unele cabluri sunt T568A.
Legătura **GND_COM ↔ GND** se face doar pe această parte (alimentatorul USB e izolat).

### 3.3 Placa de lângă contor (`meter_side`) → DTSU666

| DTSU666 | MAX485 |
|---|---|
| **24** (A) | **A** |
| **25** (B) | **B** |

DTSU666 nu are borna GND pentru RS485. Las-o așa, sursa HLK/DIN e izolată.

Restul conexiunilor contorului rămân cele din manualul Deye (pag. 19):

* L1 / L2 / L3 / N → pinii **3 / 6 / 9 / 10**
* CT1 / CT2 / CT3: fir **alb** → 13 / 16 / 19, fir **albastru** → 14 / 17 / 21
* **Săgeata CT-urilor spre invertor** (dinspre rețea spre casă)

> Dacă A/B sunt inversate nu se strică nimic, doar nu merge comunicația: le schimbi între ele.

---

## 4. Configurare firmware

Toate setările sunt în [include/config.h](include/config.h). Pentru setările tale, copiază
[include/config_local.h.example](include/config_local.h.example) în `include/config_local.h`
(fișierul e în `.gitignore`) și modifică-l acolo. **Ambele plăci se compilează cu același fișier.**

Minimul recomandat:

```c
#define NET_ID          0x5A             // același pe ambele plăci, alt număr pentru altă pereche
#define ESPNOW_CHANNEL  6                // un canal pe care routerul tău nu e foarte aglomerat
#define AP_PASSWORD     "parola-ta-123"  // AP-ul de întreținere și pagina /update
```

### Transport: ESP-NOW, routerul de acasă, sau ambele

| | ESP-NOW (`TRANSPORT_ESPNOW`) | UDP (`TRANSPORT_UDP`) | **Ambele** (`TRANSPORT_DUAL`) |
|---|---|---|---|
| Cum merg pachetele | direct ESP ↔ ESP | prin routerul tău | **pe ambele căi deodată** |
| Router necesar | nu | da | nu, dar dacă există e folosit și el |
| Dacă routerul cade | merge | contorul „dispare” | merge pe ESP-NOW |
| Dacă ESP-NOW nu ajunge | nu merge | merge | merge prin router |
| Pagina de stare | http://192.168.4.1/ (AP propriu) | IP-ul din router sau numele mDNS | ambele (AP-ul doar când e nevoie, vezi mai jos) |

În DUAL, rețeaua proprie a plăcii (AP-ul `MeterBridge-INV` / `MeterBridge-MTR`) se **oprește singură**
după ce placa e de 60 s conectată la router și vorbește cu perechea pe ESP-NOW; atunci intri pe pagină
prin router. AP-ul **pornește la loc** imediat ce routerul cade, sau după 30 s fără legătură cu perechea.
Dacă vrei AP-ul mereu pornit: `#define AP_AUTO_OFF 0` în `config_local.h`.

Când plăcile sunt conectate la router (UDP sau DUAL), le găsești și după nume (mDNS):
http://meterbridge-inv.local/ și http://meterbridge-mtr.local/. Pe Android browserul uneori nu
rezolvă `.local`: atunci folosește IP-ul din router.

Jos pe pagina de stare e butonul **Restart**: repornește placa (utilizator și parolă ca la /update).

Pentru `TRANSPORT_DUAL` pui în `config_local.h`:

```c
#define TRANSPORT       TRANSPORT_DUAL
#define WIFI_SSID       "NumeleWiFiTau"
#define WIFI_PASSWORD   "parolaWiFi"
#define ESPNOW_CHANNEL  6      // = canalul routerului (vezi mai jos)
```

**Cum lucrează modul DUAL:**

* Fiecare pachet pleacă **și** prin ESP-NOW, **și** prin router. Placa care primește îl păstrează pe primul
  sosit și îl aruncă pe dublură. Nu există „comutare”: merge calea care merge.
* Radioul ESP8266 are **un singur canal**. Cât timp e conectat la router, ESP-NOW merge pe canalul routerului.
* Când routerul cade, plăcile rămân pe ultimul canal al routerului și merg doar pe ESP-NOW.
  Reîncercarea routerului:
  * dacă ESP-NOW **nu** merge în ambele sensuri: la fiecare 30 s (`WIFI_RETRY_MS`);
  * dacă ESP-NOW merge bine: doar la 10 minute (`WIFI_RETRY_HEALTHY_MS`). La fiecare încercare ESP8266 caută
    routerul pe toate canalele câteva secunde, iar în acest timp ESP-NOW e întrerupt.
* **Router pe canal „Auto”:** merge. Cât timp routerul e pornit, plăcile îi urmează canalul. Fiecare placă
  ține minte în flash ultimul canal al routerului. Dacă una repornește cât timp routerul e căzut, revine pe
  același canal ca partenera ei. `ESPNOW_CHANNEL` se folosește doar la prima pornire, până se conectează
  prima dată la router.
* Rămâne un caz rar: routerul își schimbă canalul în timp ce una din plăci nu e conectată la el. Plăcile se
  regăsesc când revine routerul, cel târziu după `WIFI_RETRY_MS` (30 s), pentru că atunci ESP-NOW nu merge.
* **Cel mai stabil:** un **canal fix** în router (ex. 1, 6 sau 11) și același număr la `ESPNOW_CHANNEL`.

Pe pagina de stare, în modul DUAL, vezi separat:
* ESP-NOW: „ESP-NOW last rx”, „ESP-NOW both directions”;
* router: „router WiFi”, „UDP last rx”.

Așa știi care cale funcționează.

**Recomandare:**
* Dacă ai router care acoperă ambele locuri, folosește **DUAL**.
* Dacă nu, folosește **ESP-NOW**.
* **UDP** singur are rost doar dacă vrei neapărat să treacă totul prin router.

### Parametri utili

| Parametru | Implicit | Când îl schimbi |
|---|---|---|
| `INVERTER_BAUD` / `INVERTER_SERIAL_CONFIG` | 9600 / 8N1 | Ce așteaptă Deye pentru CHNT. Nu-l schimba |
| `METER_BAUD` / `METER_SERIAL_CONFIG` | 9600 / 8N1 | Dacă DTSU666 e setat altfel (ex. `SERIAL_8N2`) |
| `CACHE_MAX_AGE_MS` | 2000 | Cât de vechi poate fi un răspuns servit invertorului |
| `SYNC_WAIT_MS` | 250 | Cât se așteaptă un răspuns live la cache gol |
| `METER_RESPONSE_TIMEOUT_MS` | 300 | Timeout pentru răspunsul contorului |
| `DEBUG_LOG` | 1 | Jurnal pe GPIO2 |

---

## 5. Compilare și programare

Din rădăcina repo-ului, cu PlatformIO-ul local al proiectului:

```powershell
# compilează ambele variante
.\pio-local.ps1 run -d RS485-WiFi-Bridge

# programează placa pentru invertor
.\pio-local.ps1 run -d RS485-WiFi-Bridge -e inverter_side -t upload --upload-port COM5

# programează placa pentru contor
.\pio-local.ps1 run -d RS485-WiFi-Bridge -e meter_side -t upload --upload-port COM5
```

(Cu PlatformIO din VS Code: deschide folderul `RS485-WiFi-Bridge` și alege env-ul `inverter_side` sau `meter_side`.)

**Prima programare, prin cablu:**

1. **Scoate ESP-01 din soclu.** Pe placă, RO-ul de la MAX485 ține linia RX ocupată și programarea eșuează.
2. Leagă ESP-01 la adaptorul USB-TTL (3,3 V!): `TX→RX`, `RX→TX`, `GND`, `VCC 3,3 V` (≥ 300 mA),
   `EN→3,3 V` și **`GPIO0→GND`** (modul de programare).
3. Alimentează, apoi rulează comanda `upload` de mai sus.
4. Scoate legătura GPIO0–GND, repune ESP-ul în soclu și **etichetează plăcile: INV / MTR**.

**Actualizări ulterioare, fără cablu, din browser:**

1. Conectează telefonul sau laptopul la rețeaua `MeterBridge-INV` sau `MeterBridge-MTR` (parola = `AP_PASSWORD`).
2. Deschide http://192.168.4.1/update (utilizator `admin`, parola = `OTA_PASSWORD`, implicit egală cu `AP_PASSWORD`).
3. Încarcă `RS485-WiFi-Bridge/.pio/build/<env>/firmware.bin`.

Așa poți actualiza și placa de lângă contor fără să o demontezi.

---

## 6. Setări contor și invertor

### DTSU666

Invertorul Deye caută contorul CHNT la **adresa 1, 9600 baud**. Verifică în meniul contorului
(butonul SET; parola implicită este de obicei **701**, vezi manualul contorului):

* `Addr` = **001**
* `bAud` = **9600**
* `Prot` = **n.1** (8N1). Dacă îl lași pe altă valoare (ex. n.2), setează `METER_SERIAL_CONFIG` corespunzător.

Datorită punții, viteza magistralei de la contor poate fi diferită de cea de la invertor.

### Deye (manual: pag. 36 „System Work Mode”, pag. 41 „Advanced Function”)

Paginile din acest README sunt numerele din vizualizatorul PDF (cu 1 mai mari decât cele tipărite jos pe pagină).


* **Advanced Function → Meter Select → CHNT**
* **System Work Mode → Zero Export To CT** (contorul ia locul CT-urilor), cu sau fără **Solar Sell**,
  după cum vrei să injectezi sau nu în rețea.

---

## 7. Punere în funcțiune pas cu pas

1. **Test pe masă:** alimentează ambele plăci una lângă alta. Pe pagina de stare a oricăreia (http://192.168.4.1/),
   la „peer” trebuie să apară adresa MAC a celeilalte, cu **verde**, iar „last packet from peer” sub 1 s.
2. **Montează placa de la contor** (`meter_side`) și leag-o la 24/25. Pe pagina ei, lista
   „Requests learned from the inverter” e goală până se conectează invertorul. E normal.
3. **Montează placa de la invertor** (`inverter_side`) în portul Meter și setează „Meter Select = CHNT”.
4. În câteva secunde:
   * pe pagina **INV**: „RS485 frames ok” și „answered from cache” cresc continuu;
   * pe pagina **MTR**: apar cererile învățate (adresa 1, funcția 0x03, registre `0x2000…`) cu „ok” care crește
     și „last ok” verde;
   * pe ecranul Deye apar puterile de rețea măsurate de contor.
5. **Verifică semnul:** când consumi din rețea, Deye trebuie să arate import (săgeata vine dinspre rețea). Dacă arată
   invers, o fază sau toate au CT-ul întors. La contorul legat direct, 5(80)A, fără clame, rețeaua a intrat pe partea
   de ieșire: se mută cablurile (rețeaua la 1/4/7, casa la 3/6/9), sau pui `#define METER_REVERSED 1` în
   `config_local.h` și reîncarci placa de la contor. **Nu le face pe amândouă**, că semnul se întoarce la loc.
6. Fă un **test de cădere a legăturii**: scoate din priză placa de la contor. După ~2 s invertorul trebuie să
   raporteze contorul ca lipsă/eroare de comunicație. Notează cum se comportă invertorul tău în situația asta.
   Manualul nu o descrie, iar asta e situația „cablu rupt”.

---

## 8. Depanare

| Simptom | Cauză probabilă |
|---|---|
| „peer: none (broadcast)” pe ambele | `NET_ID` sau `ESPNOW_CHANNEL` diferit între plăci; distanță/obstacole (vezi mai jos) |
| INV: „RS485 frames ok” = 0 | A/B inversate la invertor; „Meter Select” nu e CHNT; GPIO0 ↔ DE/RE nelegat; divizorul pe RO greșit |
| INV: multe „RS485 CRC errors” | A/B inversate, lipsă GND_COM, contact slab |
| MTR: „meter timeouts” cresc, „ok” = 0 | A/B inversate la contor; `Addr`/`bAud`/`Prot` pe contor ≠ config |
| MTR: o cerere cu „fail” mare și „ok” 0 | Invertorul întreabă și o adresă care nu există (ex. al doilea contor). Inofensiv, e întrebată doar la 5 s |
| INV: „live wait timeouts” mari, cache gol | Legătură radio instabilă: mută plăcile/antenele, schimbă canalul |
| INV: „too big for radio” > 0 | Invertorul citește peste ~114 registre dintr-o dată; în ESP-NOW nu încape, treci pe UDP |

**Jurnal detaliat:** leagă GPIO2 la RX-ul unui adaptor USB-TTL (plus GND) și deschide un monitor serial la
115200 baud. La fiecare 10 s apare un rezumat, plus mesaje când se învață/uită cereri sau se pierde peer-ul.

**Rază WiFi la 30 m:** antena de pe ESP-01 e mică.

* Pune plăcile în cutii de plastic, cât mai sus, nu lipite de metal/tablou; antena (capătul cu zig-zag) liberă.
* Alege un canal ESP-NOW departe de canalul routerului (ex. router pe 1 → ESP-NOW pe 6 sau 11).
* Dacă tot nu ajunge: treci pe `TRANSPORT_UDP` prin router/mesh, sau înlocuiește ESP-01 cu un
  **ESP-07S / ESP-12 cu antenă externă**: același firmware, schimbi doar `board` în `platformio.ini`.

---

## 9. Limitări

* Legătura nu e criptată. `NET_ID` doar separă perechile; nu e o protecție împotriva cuiva rău-intenționat
  aflat în raza WiFi.
* În ESP-NOW un pachet are max. 250 de octeți, deci un răspuns Modbus de cel mult ~234 octeți (≈114 registre
  dintr-o citire). Pentru DTSU666 e suficient.
* Datele ajung la invertor cu o întârziere tipică de 0,1–0,5 s. Pentru zero-export e de ajuns.

---

## 10. Structura proiectului

```
RS485-WiFi-Bridge/
├── platformio.ini            env-uri: inverter_side, meter_side (ESP-01S, 1 MB)
├── include/
│   ├── config.h              toate setările (valori implicite)
│   └── config_local.h.example
└── src/
    ├── main.cpp
    ├── node_inverter.cpp     rolul de lângă invertor: cache + răspuns către Deye
    ├── node_meter.cpp        rolul de lângă contor: învață cererile, citește contorul în buclă
    ├── modbus_rtu.*          CRC, cadre RTU (pauza de 3,5 caractere), RS485 half-duplex cu DE
    ├── radio.*               ESP-NOW / UDP, învățarea automată a perechii
    ├── protocol.h            formatul pachetelor dintre plăci
    └── status_web.*          pagina de stare, /json, /update
```
