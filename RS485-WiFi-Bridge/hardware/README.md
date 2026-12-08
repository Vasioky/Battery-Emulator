# MeterBridge: PCB și carcasă

O placă identică pentru ambele capete: lângă invertor și lângă contor. Placa e făcută pentru fabricare acasă
pe un **CNC 3018 cu laser și motor**, cu **mască de lipire UV**. Carcasa se imprimă 3D.

| Componentă (sus) | Spatele (SMD, partea cu cupru) | Partea cu cupru |
|---|---|---|
| ![](pcb/output/preview/assembly_top.png) | ![](pcb/output/preview/assembly_bottom_smd.png) | ![](pcb/output/preview/copper_side.png) |

![](enclosure/output/preview_open.png)

* Placă cu un singur strat de cupru (pe spate), **72 × 72 mm**, 4 găuri M3.
* **Alimentare 12 V** pe J1 → diodă de protecție D1 (1N4007) → modulul **step-down LM2596** setat la **5,0 V** → MAX485 și AMS1117 (3,3 V pentru ESP-01).
* Piesele THT stau pe față: socluri pentru ESP-01 și modulul MAX485, borne, condensatori.
* Piesele SMD stau pe spate, pe partea cu cupru: AMS1117 (SOT-223) și rezistori/condensatori 1206, ușor de lipit cu ciocanul.
* ESP-01 iese peste marginea din stânga, deci **antena nu stă deasupra cuprului** și are rază mai bună.
* Masa (GND) e o suprafață de cupru umplută. E nevoie de o singură punte, **JP1** (0 Ω sau o sârmă).
* Textele de pe cupru sunt gravate în masă și se citesc corect privind dinspre cupru.

Toate fișierele sunt deja generate în `pcb/output/` și `enclosure/output/`. Scripturile Python trebuie rulate
doar dacă schimbi ceva (vezi §9).

---

## 0. ÎNAINTE de orice: verifică modulele tale

Placa e desenată pe modulele din poze. Verifică-le pe ale tale **înainte să corodezi placa**:

1. **MAX485 (modulul albastru „TTL to RS-485”, cu 4 pini la fiecare capăt):**
   * Ține-l **cu cipul în sus** și cu **borna verde spre dreapta**. Pinii din stânga trebuie să fie, de sus în jos,
     **RO, RE, DE, DI**, iar cei din dreapta **VCC, B, A, GND**. Așa e în poza modulului tău. ✔
   * **Măsoară distanța dintre cele două șiruri de pini**, de la centrul unui pin la centrul celuilalt. Ar trebui
     să fie **40,6 mm** (1,6″). Dacă e alta, regenerezi placa cu
     `python generate_pcb.py --max485-pitch <valoarea>`.
2. **ESP-01:** ține-l **cu componentele în sus** și **antena (zig-zagul) spre stânga**. Pinii, după eticheta de pe spatele modulului:
   * coloana din **stânga** (spre antenă), de jos în sus: **GND, IO2, IO0, RX**;
   * coloana din **dreapta**, de jos în sus: **TX, EN, RST, 3V3**.

   Dacă la modulul tău e altfel, **oprește-te** și spune-mi: placa trebuie desenată în oglindă.
3. **Step-down LM2596** (modulul albastru, cu un pin în fiecare colț):
   * Ține-l **cu componentele în sus** și **intrarea (IN) spre dreapta**. Pinii **IN+** și **OUT+** trebuie să fie pe
     latura de **jos**, iar **IN−** și **OUT−** pe latura de **sus**. Pe placă e marcat la fel.
     Dacă la tine „+” e sus când IN e la dreapta, spune-mi.
   * **Măsoară distanța dintre găuri:** IN–OUT ≈ **40,0 mm**, „+”–„−” ≈ **17,8 mm**. Dacă e altfel, regenerezi placa cu
     `--buck-pitch-x` / `--buck-pitch-y`.

### Probă înainte de placa reală

* **Pe hârtie:** tipărește [pcb/output/print/fit_check_1to1_A4.pdf](pcb/output/print/fit_check_1to1_A4.pdf) la
  **100 % / Actual size**, fără „Fit to page”. Verifică cu rigla că pătratul are exact **20 × 20 mm**.
  * Pune modulele peste fața „COMPONENT SIDE”: ESP-01 cu antena spre stânga, MAX485 cu borna spre dreapta,
    LM2596 cu IN spre dreapta. Pinii trebuie să cadă pe centrele găurilor.
  * Pentru o probă mai bună, lipește foaia pe un carton și înțeapă găurile cu un ac.
* **Imprimat 3D:** [enclosure/output/pcb_fit_test_plate.stl](enclosure/output/pcb_fit_test_plate.stl) are **0,6 mm**
  grosime, conturul și găurile exacte ale plăcii (puțin mai mari, ca să compenseze imprimarea). Pe ea sunt gravate
  contururile modulelor și „TOP”.
  * Împinge prin ea soclurile, bornele și pinii LM2596, pune modulele și așaz-o în carcasă pe cele 4 distanțiere.
  * Imprim-o cu straturi de 0,2 mm, fără brim mare.

---

## 1. Ce îți trebuie

**Pentru placă (x2):**

| Material | Observații |
|---|---|
| Textolit FR4 simplu placat, 1,6 mm (merge și dublu placat, vezi §3) | bucăți de **cel puțin 85 × 85 mm** (placa + 5 mm margine pe fiecare parte) |
| Vopsea spray **neagră mată** | stratul de protecție pe care îl arde laserul |
| Soluție de corodare | clorură ferică, persulfat de sodiu sau HCl + apă oxigenată |
| Mască de lipire UV (verde) + lampa UV | + o folie transparentă și un card pentru întins |
| Acetonă, alcool izopropilic, burete abraziv fin | |
| Burghiu **1,0 mm** (pentru toate găurile), freză **2,0 mm** (pentru contur) | opțional un V-bit 20° (metoda alternativă de frezare) |
| Placă de sacrificiu (MDF/placaj) + 2 rigle pentru un „colțar” pe masa CNC | ca să pui placa înapoi exact în același loc |

**Piese (pentru fiecare placă):** vezi [pcb/output/BOM.csv](pcb/output/BOM.csv).

| Ref | Piesă | Unde |
|---|---|---|
| PS1 | modul step-down **LM2596** (43 × 21 mm) + 4 pini tată, **setat la 5,0 V** | față |
| D1 | orice diodă de 1 A cu fire: **1N4007** (1N4001–1N4007), 1N5819, 1N5822, pas 10,16 mm. Se găsește în orice alimentator vechi. Fără diodă: o sârmă (dar fără protecție la inversare) | față |
| U2 | soclu mamă 2×4, 2,54 mm (pentru ESP-01S) | față |
| M1, M2 | 2× soclu mamă 1×4, 2,54 mm (pentru modulul MAX485) | față |
| J1 | bornă cu șurub 2P, pas 5,08 (GND, **+12V**) | față |
| J2 | bornă cu șurub 3P, pas 5,08 (B, A, GND) | față |
| J3 | pini tată 1×2 (jurnal: IO2, GND) | față |
| C1, C2 | 47 µF / 16 V electrolitic, Ø5 mm, pas 2,5 | față, **atenție la polaritate** |
| U1 | AMS1117-3.3, SOT-223 | spate |
| R1 | 1 kΩ 1206 | spate |
| R2 | 2 kΩ 1206 (merge și 1,8k–2,2k) | spate |
| R3, R4 | 10 kΩ 1206 | spate |
| C3 | 100 nF 1206 | spate |
| JP1 | 0 Ω 1206 **sau o sârmă** lipită peste cele două paduri | spate |
| — | 4× șurub M3×8 autofiletant (placa) + 4× M3×12 (capacul) + 4× M3×10 (adaptorul DIN, opțional) | |

**Programe:** LaserGRBL (pentru laser) și Candle, UGS sau bCNC (pentru motor). LaserGRBL trimite și G-code obișnuit.

---

## 2. Fișierele și ordinea lor

| Pas | Fișier | Mașina | Placa |
|---|---|---|---|
| test | `pcb/output/laser/0_power_test.gcode` | laser | o bucată vopsită de probă |
| 1 | `pcb/output/laser/1_copper_etch_mask.gcode` (sau `.png` / `.svg`) | laser | **cuprul în sus** |
| 1b | `pcb/output/laser/1b_zero_marks.gcode` (doar cruciulițele; sunt deja incluse în pasul 1) | laser | cuprul în sus, înainte să miști placa |
| 2 | corodare | — | — |
| 3 | `pcb/output/laser/3_soldermask_open_pads.gcode` | laser | **cuprul în sus**, după masca UV |
| 4 | `pcb/output/laser/5_marking_bottom.gcode` (opțional) | laser | cuprul în sus |
| 5 | `pcb/output/cnc/6_drill.gcode` (toate cele 33 de găuri, burghiu 1,0 mm) | motor | cuprul în sus |
| 6 | `pcb/output/cnc/7_holes_and_outline.gcode` | motor | cuprul în sus |
| 7 | `pcb/output/laser/4_marking_top.gcode` | laser | **componentele în sus**, după decupare |
| alt. | `pcb/output/cnc/alt_isolation_milling.gcode` | motor + V-bit | în loc de pașii 1–2 |
| alt. | `pcb/output/laser/alt_soldermask_photomask_print.png` | imprimantă | în loc de pasul 3 |

Fișierele pentru partea cu cupru sunt **deja în oglindă**. Nu le mai oglindi în program.

**Originea X0 Y0** e colțul din stânga-jos al plăcii, așa cum îl vezi în poziția de lucru.

* La joburile cu cuprul în sus (1, 3, 4, 5, 6), originea e colțul semifabricatului **+5 mm pe X și pe Y**.
  Conturul are nevoie de acești 5 mm pentru freză.
* **Originea se reface** de fiecare dată când scoți placa, schimbi laserul cu motorul sau oprești CNC-ul.

**Alinierea pe o placă deja corodată** (la fel pentru laser și pentru motor):

1. Adu punctul laserului sau vârful burghiului pe **centrul cruciuliței din stânga-jos** și trimite `G10 L20 P1 X0 Y0`.
   Cealaltă cruciuliță, din dreapta-sus, e la `X72 Y72`.
   Dacă placa n-are cruciulițe, folosește **centrul padului pătrat „B”** (jos) și trimite `G10 L20 P1 X27 Y5.5`.
2. Verifică: la `X66 Y18` trebuie să fie exact pe **padul pătrat de lângă „LOG”**. Dacă e alături, rotește puțin placa
   și repetă pasul 1.

---

## 3. Pregătirea

1. Taie semifabricatul (≥ 85 × 85 mm), șlefuiește cuprul fin (hârtie 800–1000 sau burete abraziv) și degresează cu
   alcool. Nu mai atinge cuprul cu degetele.
2. Dă **2 straturi subțiri** de vopsea neagră mată pe cupru. Lasă-le să se usuce bine (după instrucțiunile vopselei).
   * **Textolit dublu placat:** șlefuiește și degresează ambele fețe, dar vopsește **doar fața cu traseele**. Cealaltă
     față rămâne cupru gol și se dizolvă complet la corodare (§4). Dacă ajunge vopsea pe ea, șterge-o cu acetonă.
     Cuprul de pe fața componentelor trebuie să dispară: altfel atinge picioarele pieselor în găuri și le scurtcircuitează.
3. Montează pe masa CNC un **colțar**: două rigle drepte la 90°, prinse cu șuruburi sau bandă dublu-adezivă,
   peste o placă de sacrificiu.
4. Pune semifabricatul **cu cuprul în sus**, lipit de colțar, și prinde-l cu bandă.
5. Pune punctul laserului exact pe **colțul din stânga-jos al semifabricatului** și trimite `G10 L20 P1 X-5 Y-5`.
   Originea ajunge astfel la 5 mm în interior.

---

## 4. Cuprul (laser + corodare)

1. Activează **modul laser în GRBL**: `$32=1` și `$30=1000`. Focalizează laserul pe suprafața plăcii.
2. **Testul de putere:** rulează `0_power_test.gcode` pe o bucată vopsită de probă. Iese o grilă de 5 × 5 pătrate:
   * coloanele sunt puterea, S200 … S1000;
   * rândurile sunt viteza, F600 … F2500.

   Alege **cea mai mică putere** la care vopseaua dispare complet și rămâne cupru curat. Regenerezi apoi cu
   `--laser-power` și `--laser-feed` (vezi §9), sau înlocuiești în fișier `S800` și `F1500` cu valorile tale.
3. Rulează `1_copper_etch_mask.gcode`. Laserul arde vopseaua **acolo unde cuprul trebuie îndepărtat**: întâi
   contururile, apoi o umplere cu linii la 0,08 mm. Durează cam o oră.
   * Poți folosi și imaginea `1_copper_etch_mask.png` în LaserGRBL: Import → **dimensiune exactă 72 × 72 mm**,
     negru = laser pornit, originea în colțul stânga-jos.
4. Șterge ușor reziduul cu un șervețel uscat. Verifică cu o lupă că **toate spațiile dintre piste** sunt curate,
   pe toată lățimea de 0,5 mm. Dacă nu, mai rulează o dată (placa nu se mișcă).
5. **Corodează**:
   * clorură ferică încălzită la 40–50 °C, cu agitare, 10–20 min;
   * sau persulfat de sodiu, ~50 °C.
   * **Dublu placat:** pune mai multă soluție (se dizolvă tot cuprul de pe o față) și întoarce placa din când în
     când, sau ține-o vertical. Gata când fața de sus e fibră curată, translucidă, și spațiile de jos sunt curate.

   Scoate placa când spațiile sunt complet curate. Clătește.
6. Curăță vopseaua cu acetonă. Verifică cu multimetrul că **nu sunt scurtcircuite** între piste vecine.

> **Alternativa fără corodare:** frezare de izolare cu V-bit, `cnc/alt_isolation_milling.gcode`, cu `$32=0`.
> Cere placă perfect plană (autolevel / height map în Candle sau bCNC).

---

## 5. Masca de lipire (UV)

1. Pune placa înapoi în colțar, cu cuprul în sus.
2. Întinde un **strat subțire** de mască UV peste toată placa. Pune deasupra o folie transparentă și întinde
   uniform cu un card, fără bule.
3. **Expune la UV întreaga placă**, fără mască foto (5–10 min, după lampă). Scoate folia și mai expune câteva minute.
4. Rulează `3_soldermask_open_pads.gcode`, de **2–4 ori**, până se vede cuprul pe toate padurile. Laserul arde
   masca de pe paduri.
5. Freacă padurile cu alcool izopropilic și burete abraziv / creion cu fibră de sticlă. Trebuie să rămână cupru
   curat și strălucitor.
6. (Opțional) `5_marking_bottom.gcode`, cu putere mică: scrie pe mască etichetele R1, R2, U1 ….

> **Alternativa cu imprimantă:** tipărește `print/soldermask_film_A4.pdf` (4 copii pe o foaie A4, cu pătrat
> de control de 20 mm) la scară 100% pe folie transparentă și pune-o **cu tonerul în jos** pe masca încă
> neexpusă, cu cruciulițele peste cele corodate în colțuri. Padurile ies negre, adică neexpuse. Expui și speli
> masca neîntărită cu alcool sau acetonă.

---

## 6. Găuri și decupare (motor)

1. Oprește CNC-ul, scoate laserul și montează motorul. Trimite **`$32=0`** și `$30=1000`: cu `$32=1` motorul s-ar opri la
   fiecare deplasare și ar rupe burghiul. Pune placa de sacrificiu sub textolit și refă alinierea din §2.
2. Pune burghiul de **1,0 mm**, setează Z0 pe cupru (cu o foaie de hârtie: `G10 L20 P1 Z0.1`) și rulează
   `6_drill.gcode`: toate cele 33 de găuri, fără schimbare de burghiu. Bornele J1/J2, D1 și pinii LM2596 sunt
   desenate pentru 1,3 mm: încearcă piesele și, unde un picior nu intră, mărește gaura de mână cu un burghiu de 1,3–1,5 mm.
3. `7_holes_and_outline.gcode`: **freză 2,0 mm**, cu Z0 refăcut. Taie cele 4 găuri M3 și conturul în treceri de 0,2 mm, încet (200 mm/min), ca freza să nu tragă placa de pe bandă.
   Lasă **4 punți** (taburi) de 0,8 mm grosime care țin placa. La sfârșit le tai cu un cuter și șlefuiești marginea.
4. (Opțional) **Marcajul pe față:** întoarce placa decupată **cu componentele în sus**, lipită de colțar, și pune
   originea **exact în colțul colțarului** (salveaz-o ca G55). Apoi `$32=1` și `4_marking_top.gcode` cu putere mică.
   Laserul scrie conturul pieselor, numele pinilor ESP-01 și MAX485, „+” la condensatori și „INV [ ] / MTR [ ]”.
   Bifează căsuța potrivită pentru fiecare placă.

---

## 7. Lipirea și testarea

**Ordinea:**

0. **Reglează întâi LM2596, separat de placă:** dă-i 12 V pe IN, pune multimetrul pe OUT și rotește trimmerul
   (de multe ori) până citești **5,0 V**. Din fabrică pot ieși și 20 V sau mai mult, iar asta ar arde ESP-ul și MAX485.
1. **Pe spate (cupru), SMD:** U1 (AMS1117), R1–R4, C3, JP1 (rezistor 0 Ω sau sârmă). Urmărește
   [assembly_bottom_smd.png](pcb/output/preview/assembly_bottom_smd.png), care e văzut dinspre cupru:
   * **U1:** radiatorul lat (tab-ul) spre marginea plăcii, cei 3 pini spre interior;
   * R1 = **1k**, R2 = **2k**, R3/R4 = **10k**.
2. **Pe față, THT, lipite pe partea cu cupru:** **D1 (banda diodei în sus, spre LM2596 / padul pătrat, ca în marcaj)**, J3, soclurile (2×4 pentru ESP, 2× 1×4 pentru MAX485), C1 și C2
   (**piciorul lung „+” în padul pătrat**, marcat „+”), bornele J1 și J2, iar la sfârșit **LM2596**:
   4 pini tată în colțurile modulului, cu componentele în sus și IN spre dreapta (IN+ pe padul pătrat).

**Testul, FĂRĂ module în socluri:**

1. Alimentează **12 V** pe J1 (GND / +12V), de preferat dintr-o sursă cu limită de curent (~150 mA).
2. Măsoară **5,0 V** între **VCC** și **GND** pe soclul M2 (MAX485). Dacă e altă valoare, oprește și reglează LM2596.
3. Măsoară **3,3 V** între pinii **3V3** și **GND** ai soclului ESP-01 (marcați pe placă).
4. Abia apoi pune modulele:
   * **MAX485:** cu cipul în sus, borna lui verde spre dreapta (spre J1);
   * **ESP-01:** cu componentele în sus, **antena în afara plăcii, spre stânga**.

**Legături:**

| Placa de la invertor | Placa de la contor |
|---|---|
| J2: **B** ← pin 1 RJ45 (alb-portocaliu), **A** ← pin 2 (portocaliu), **GND** ← pin 3 (alb-verde) | J2: **A** ← borna **24** DTSU666, **B** ← borna **25**, GND neconectat |
| J1: **12 V** (7–30 V merge, LM2596 suportă până la 40 V) | J1: **12 V** dintr-o sursă DIN / adaptor, după o siguranță |

Pe placă, R1/R2 formează deja divizorul 5 V → 3,3 V pentru RX, iar DE/RE sunt legate la IO0. Nu mai trebuie
nimic din §3 al README-ului principal.

**Jurnalul** de depanare: J3 (IO2 + GND) → RX-ul unui adaptor USB-TTL, la 115200 baud.

**Programare cu ESP-01 pe placă:** nu se poate prin soclu. Scoate ESP-01 și programează-l în adaptor (vezi
README-ul principal, §5). După aceea actualizezi din browser (`/update`).

---

## 8. Carcasa (imprimare 3D)

| Fișier | Ce e |
|---|---|
| `enclosure/output/enclosure_base.stl` | cutia: se imprimă **cu fundul pe pat**, fără suporturi |
| `enclosure/output/enclosure_lid.stl` | capacul: e deja întors, **cu fața pe pat** |
| `enclosure/output/din_rail_adapter.stl` | adaptorul pentru șină DIN: e deja întors, **cârligele în sus**, fără suporturi |
| `enclosure/output/*.step` | aceleași piese ca solide, pentru Fusion 360 (File → Open) |
| `enclosure/output/assembly.step` | cutie + placă cu module + capac + adaptor DIN + o bucată de șină, la locul lor |

* Dimensiuni exterioare ≈ **112 × 89 × 34 mm**, cu urechile de prindere și cu capacul.
* Material **PETG** (sau ASA): în tablou se încălzește, iar PLA se poate deforma. Straturi de 0,2 mm, 3 pereți, 20–25 % umplere.
* Placa se prinde în 4 distanțiere cu **M3×8 autofiletante**. Capacul se prinde în cele 4 coloane din colțuri cu **M3×12**.
* Prin **fanta din față** intră firele la bornele J1 / J2 (cablul de rețea pentru RS485 și alimentarea).
* Cele **două urechi** de la capete (gaură Ø4,5) servesc la prinderea pe perete / în tablou.

### Prinderea pe șină DIN (TS35)

![](enclosure/output/preview_din_back.png)

* `din_rail_adapter.stl` este o placă de 4 mm care se prinde **pe spatele cutiei** cu **4× M3×10 autofiletante**
  în cele 4 coloane din colțuri. Cutia are deja găurile de pilot (Ø2,5, adânci de 11 mm) de jos.
* Șina merge **pe lungimea cutiei**, iar fanta pentru fire ajunge **jos**. Pe spatele adaptorului scrie „SUS / UP”.
* **Sus** e un cârlig fix. **Jos** e un zăvor cu arc: o lamă care alunecă, ținută de 4 brațe subțiri.
* **Montare:** agăți cârligul de sus pe marginea de sus a șinei, apoi apeși partea de jos până face clic.
* **Demontare:** bagi o șurubelniță plată în fanta din urechiușa de jos, tragi zăvorul în jos ~2 mm și ridici
  cutia de jos.
* Se imprimă **din PETG** (PLA e casant pentru arc): 0,2 mm, **4 pereți**, 30 % umplere. Planul cu cutia pe pat,
  cârligele în sus. Buza cârligelor are o consolă de 2 mm care iese bine și fără suporturi.
* Dacă zăvorul e prea tare sau prea moale, schimbă `BEAM_T` (grosimea brațelor, 1,2 mm) în `generate_enclosure.py`.
  Pentru o șină cu altă grosime a buzei (unele au 1,5 mm la 15 mm adâncime), schimbă `RAIL_LIP`.
* Cutia e din plastic, iar antena ESP-01 stă liberă în capătul din stânga. Nu o pune într-o cutie metalică.

---

## 9. Regenerare / modificări

Scripturile descriu toată placa și toată carcasa în cod. Orice modificare acolo regenerează toate fișierele.

```powershell
cd RS485-WiFi-Bridge\hardware
python -m venv .venv ; .\.venv\Scripts\pip install -r requirements.txt
cd pcb ;       ..\.venv\Scripts\python generate_pcb.py --laser-power 700 --laser-feed 1200
cd ..\enclosure ; ..\.venv\Scripts\python generate_enclosure.py
```

Opțiuni utile pentru `generate_pcb.py`:

| Opțiune | Implicit | Ce face |
|---|---|---|
| `--max485-pitch` | 40.64 | distanța dintre șirurile de pini ale modulului MAX485 |
| `--buck-pitch-x` / `--buck-pitch-y` | 40.0 / 17.8 | distanța dintre găurile modulului LM2596 (IN–OUT / „+”–„−”) |
| `--laser-power` / `--laser-feed` | 800 / 1500 | arderea vopselei |
| `--mask-power` | 1000 | arderea măștii de pe paduri |
| `--mark-power` / `--mark-feed` | 400 / 800 | marcajul (text) |
| `--laser-spot` | 0.08 | distanța dintre liniile de umplere |
| `--outline-tool` | 2.0 | diametrul frezei pentru contur |
| `--outline-step` / `--outline-feed` | 0.2 / 200 | adâncimea unei treceri pe contur și viteza |
| `--tab-thickness` | 0.8 | cât textolit rămâne în fiecare punte |
| `--drill` | 1.0 | burghiul folosit pentru toate găurile |
| `--drill-depth` / `--outline-depth` | 1.9 / 1.8 | adâncimi (textolit de 1,6 mm) |
| `--spindle` | 1000 | turația (valoarea S) motorului |

Scriptul verifică singur, la fiecare rulare:
* distanța minimă dintre piste;
* că fiecare semnal e conectat complet;
* că textul nu atinge piste sau paduri.

Dacă ceva nu e în regulă, afișează **PROBLEMS** și se oprește. Generatorul de carcasă verifică la fel că nicio
piesă nu atinge pereții sau capacul.

**Fusion 360:** deschide `assembly.step` (sau `enclosure_base.step` / `enclosure_lid.step`) cu File → Open.
Piesele vin ca solide editabile, așa că poți muta fanta sau adăuga găuri pentru presetupe cu Direct Edit / Press Pull.
