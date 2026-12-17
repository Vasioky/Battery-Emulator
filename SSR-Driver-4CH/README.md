# SSR-Driver-4CH: comandă pentru 4 relee solide DD, de la 3,3 V

Placa ia semnalele de 3,3 V de la LilyGO și alimentează intrările releelor solide (SSR-xxDD) din **12 V**,
printr-un tranzistor pe fiecare canal. Așa SSR-urile pornesc sigur și pe frig.

| Fața componentelor | Ce rămâne după frezare (partea cu cupru) |
|---|---|
| ![](output/preview/assembly_top.png) | ![](output/preview/isolation_milling.png) |

* Placă **68 × 46 mm**, un singur strat de cupru (pe spate), 4 găuri M3.
* **v1.1:** paduri mari (borne 3,4 mm, rezistori/diodă 2,8 mm, tranzistori 2,6 mm), trasee de 1,0 mm (semnal) și 1,6 mm (12 V).
* **Numai piese cu terminale (THT)**, fără SMD.
* Se face pe **CNC 3018**: frezare de izolare cu V-bit, găurire, decupare. Nu e nevoie de corodare.
* Masa (GND) e o suprafață de cupru. Textele de pe cupru se citesc corect privind dinspre cupru.

## Schema unui canal

```
+12V ──────────────── borna „+”  ──► intrarea (+) a SSR-ului (borna 3)
                      borna „−”  ──► intrarea (−) a SSR-ului (borna 4)
                          │
                          C
IN ──[R 1 kΩ]──┬───────── B   Q 2N2222A
               │          E
           [R 10 kΩ]      │
               │          │
GND ───────────┴──────────┘
```

* **1 kΩ în bază:** ~2,5 mA din GPIO, iar tranzistorul e saturat cu rezervă și pe frig.
* **10 kΩ între bază și GND:** SSR-ul stă oprit cât timp ESP32 pornește.
* **D1 (1N4007)** pe intrarea de 12 V: protejează placa dacă inversezi plusul cu minusul.

## Piese

| Ref | Piesă | Buc. |
|---|---|---|
| Q1–Q4 | **2N2222A / PN2222A**, TO-92 (merg și BC337 / S8050, vezi mai jos) | 4 |
| R1–R4 | rezistor **1 kΩ**, 0,25 W | 4 |
| R5–R8 | rezistor **10 kΩ**, 0,25 W | 4 |
| D1 | **1N4007** (orice diodă de 1 A) | 1 |
| J1 | bornă cu șurub **5 poli**, pas 5,08 (o bornă de 3 poli + una de 2, prinse una de alta): GND, PRE, POS, NEG, BMS | 1 |
| J2 | bornă cu șurub 2 poli, pas 5,08 (alimentare) | 1 |
| J3–J6 | bornă cu șurub 2 poli, pas 5,08, spre SSR-urile PRE, POS, NEG, BMS | 4 |
| | 4 șuruburi M3 + distanțiere | |

**Pentru fabricare:**
* textolit FR4 simplu placat, 1,6 mm, de cel puțin **78 × 56 mm** (placa plus 5 mm de margine pe fiecare parte);
* V-bit 20°–30° cu vârf de 0,1 mm;
* **burghiu de 1,2 mm** pentru toate găurile (de preferat din carbură, pentru PCB);
* **freză de 1 mm** pentru găurile M3 și contur.

## 0. Înainte de orice: pinii tranzistorului

Pe placă, tranzistorul stă **cu fața plată spre rezistori**. Pinii de pe placă sunt, de la stânga la dreapta,
**E, B, C**, așa că se potrivesc direct cu **PN2222A / 2N2222A în capsulă de plastic** (E-B-C).

Găurile sunt **în triunghi**: E și C pe un rând, iar B cu 2,2 mm mai jos, spre rezistori. Așa toate trei au paduri
rotunde mari (2,6 / 2,4 mm), cu loc de lipit și după găurirea de 1,2 mm. **Îndoaie piciorul din mijloc puțin în față**
(spre fața plată) înainte să-l bagi.

**Verifică-l cu multimetrul** pe poziția de diodă:
1. Baza e pinul comun. Ține vârful **roșu pe bază**, apoi atinge cu negrul pe rând ceilalți doi pini: pe amândoi
   trebuie să vezi ~0,6–0,7 V.
2. Pinul cu valoarea puțin mai mare e **emitorul (E)**.

* **BC337 sau S8050** au pinii C-B-E: îi montezi **rotiți cu 180°**, cu fața plată spre borne.
* Dacă baza nu e pinul din mijloc, nu se potrivește: alege alt tranzistor.

## 1. Probă pe hârtie

Tipărește [output/print/fit_check_1to1_A4.pdf](output/print/fit_check_1to1_A4.pdf) la **100 % / Actual size**.
Pătratul trebuie să aibă exact 20 × 20 mm.

Înfige bornele în desenul de sus, „COMPONENT SIDE”: pinii trebuie să cadă pe centrele găurilor.

## 2. Fabricare pe CNC (Candle, la 192.168.0.20:23)

Toate fișierele sunt în [output/cnc/](output/cnc/) și se rulează **cu cuprul în sus**. Între joburi **nu muți placa**.

1. **Prinde placa.** Prinde textolitul cu bandă dublu-adezivă pe o placă de sacrificiu, lipit de un colțar.
2. **Setează originea.** Du vârful sculei exact pe colțul din stânga-jos al textolitului și trimite
   `G10 L20 P1 X-5 Y-5`. Originea ajunge la 5 mm în interior, iar decuparea are loc să iasă din placă.
3. **Frezarea de izolare:** `1_isolation.gcode`
   * Montează V-bit-ul, `$32=0`, apoi pune Z0 pe cupru cu sonda (crocodil + placa).
   * În Candle fă un **Heightmap** pe zona plăcii (68 × 46 mm, grilă cam 5 × 4 puncte) și activează-l
     înainte să pornești. Cuprul trebuie să fie plan în 0,03 mm.
   * Adâncime 0,08 mm, 3 treceri în jurul fiecărui traseu, apoi textele. Durează ~15 min.
   * **Verifică cu lupa** că s-a tăiat peste tot până la fibră, mai ales între picioarele tranzistorilor
     și între paduri. Dacă nu, coboară Z0 cu 0,02 mm și mai rulează o dată.
   * **Fără heightmap:** `1_isolation_no_heightmap.gcode`. Același traseu, dar 0,15 mm adâncime, tăiat în
     3 trepte de 0,05 mm. Între trepte freza nu se ridică, coboară direct la treapta următoare. Z0 îl pui o
     singură dată, în mijlocul plăcii. Placa trebuie lipită pe toată suprafața și să fie plană în ±0,08 mm.
     Durează ~45 min. Axa Z nu are voie să piardă pași: fișierul ridică freza de 222 de ori.
4. **Găurirea:** `2_drill.gcode`
   * Montează **burghiul de 1,2 mm**, pune din nou Z0 pe cupru și rulează. Sunt 45 de găuri, toate de 1,2 mm,
     deci nu lărgești nimic de mână.
5. **Găurile M3 și conturul:** `3_holes_and_outline.gcode`
   * Montează **freza de 1 mm**, pune Z0 pe cupru și rulează. Taie 0,15 mm la fiecare trecere, cu 150 mm/min,
     ca să nu se rupă freza. Durează ~25 min.
   * Dacă ai o freză de 2 mm, poți regenera cu `--outline-tool 2 --outline-step 0.2 --outline-feed 200`.
   * Rămân 4 punți subțiri care țin placa. Taie-le cu cutterul și pilește marginile.
6. **Verifică placa.** Curăță cuprul cu burete abraziv și alcool. Cu multimetrul, verifică că **nu e scurtcircuit**:
   * între +12V și GND;
   * între pinii vecini ai bornelor;
   * între cele trei picioare ale fiecărui tranzistor.
7. **Masca de lipire UV** (opțional, dar recomandat). Se face **după decupare**, pe placa deja găurită:
   * Tipărește [output/print/soldermask_film_A4.pdf](output/print/soldermask_film_A4.pdf) la **100 %** pe folie
     transparentă, cu toner cât mai închis. Pe foaie sunt 4 copii, deci ai rezervă, și un pătrat de control de 20 mm.
   * Padurile ies **negre**: acolo masca nu se întărește și se spală.
   * Întinde un strat subțire de mască pe cupru. Pune filmul **cu tonerul în jos**, cu conturul desenat exact peste
     marginea plăcii și cercurile peste găurile M3. Prin găurile plăcii vezi dacă padurile negre stau centrat.
   * Expune la UV (5–10 min, după lampă), spală masca neîntărită de pe paduri cu alcool sau acetonă, apoi mai expune
     câteva minute fără film, ca să se întărească complet.
8. **Opțional:** `output/laser/marking_top.gcode` scrie cu laserul etichetele pe fața componentelor
   (`$32=1`, cu fața componentelor în sus).

> Ai și fișiere Gerber + Excellon în [output/gerber/](output/gerber/), dacă vrei FlatCAM sau o fabrică de PCB-uri.

## 3. Lipire

Ordinea de lipire, de la piesele joase la cele înalte:
1. rezistorii (R1–R4 = **1 kΩ**, R5–R8 = **10 kΩ**, sunt scriși pe placă);
2. D1, cu **dunga spre padul pătrat**, adică în sus;
3. tranzistorii, cu fața plată spre rezistori și piciorul din mijloc îndoit în față;
4. bornele, cu intrarea firelor spre marginea plăcii.

Padurile de GND au „spițe” (thermal relief), ca să se lipească ușor.

## 4. Conexiuni

| Placă | Merge la |
|---|---|
| J2 **+12V / GND** | aceeași sursă de 12 V care alimentează LilyGO-ul |
| J1 **GND** | GND pe LilyGO |
| J1 **PRE** | GPIO25, precharge |
| J1 **POS** | GPIO32, contactorul pozitiv |
| J1 **NEG** | GPIO33, contactorul negativ |
| J1 **BMS** | GPIO18, BMS power (în interfața web lasă BMS power pe **GPIO18**: varianta GPIO25 e deja PRE) |
| bornele **PRE / POS / NEG / BMS**, pinul **+** | borna **3 (+)** de la intrarea SSR-ului cu același nume |
| bornele **PRE / POS / NEG / BMS**, pinul **−** | borna **4 (−)** de la intrarea SSR-ului cu același nume |

**Ieșirea SSR-ului DD are polaritate:**
* curentul intră pe **1 (+)** și iese pe **2 (−)**: +12V → bobina contactorului → SSR 1(+) → SSR 2(−) → GND;
* dacă o inversezi, contactorul rămâne tras permanent;
* pune o **diodă 1N4007 direct pe bobina fiecărui contactor**, cu catodul spre +12V.

**În Battery-Emulator, lasă PWM-ul contactoarelor dezactivat.** SSR-urile DD sunt prea lente pentru 20 kHz și se încing.

## 5. Probă înainte de baterie

1. Alimentează placa din 12 V, **fără LilyGO**, cu SSR-urile legate la J3–J6 și fără sarcină pe ieșiri.
   Niciun LED de pe SSR-uri nu trebuie să fie aprins.
2. Cu un fir, atinge pe rând **PRE, POS, NEG, BMS la 3,3 V** de pe LilyGO. LED-ul SSR-ului corespunzător trebuie să se aprindă.
   Pe borna „−” a canalului trebuie să măsori sub 0,3 V față de GND.
3. Abia apoi legi LilyGO-ul și verifici din interfața web că fiecare contactor se închide și se deschide.

## Regenerare

```
pip install shapely pillow
python generate_pcb.py                     # implicit: V-bit 0,2 mm, 0,08 mm adâncime, 3 treceri
python generate_pcb.py --iso-depth 0.1     # dacă V-bit-ul tău taie mai îngust
python generate_pcb.py --iso-step 0.04     # izolarea normală în trepte de 0,04 mm
python generate_pcb.py --nohm-depth 0.12 --nohm-step 0.04   # varianta fără heightmap mai puțin adâncă
```

Scriptul face singur verificarea DRC și a conexiunilor. Dacă ceva nu e în regulă, afișează `PROBLEMS:`.
