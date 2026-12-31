# Gridfinity Studio | Helge Johnsen

[![Gridfinity Studio](assets/og-image.jpg)](https://gridfinity.helgejohnsen.no/)

**Live app:** [gridfinity.helgejohnsen.no](https://gridfinity.helgejohnsen.no/)

En frittstående, null-avhengighets 3D CAD-generator i nettleseren for **Gridfinity** (42 × 42 mm modulsystem) med sanntids WebGL-forhåndsvisning, automatisk lokal lagring (`localStorage`) og vanntett (manifold) eksport til `.STL`, `.OBJ` og OpenSCAD (`.SCAD`).

## Funksjoner

1. **Baseplate-generator**
   - Skuffemål i millimeter med automatisk rutenett, sentrert fyllramme og automatisk oppdeling (*Bed Splitter*) for valgt 3D-printer (standard: **Creality SPARKX i7 — 260×260 mm**, pluss populære modeller fra Creality, Bambu Lab, Elegoo, Prusa, Anycubic, QIDI, Voron m.fl.).
   - Varianter: *Lettvekt* (4,65 mm), *Solid* (6,05 mm) og *Magnet* (7,85 mm med 6×2 mm lommer og valgfrie M3-hull).

2. **Oppbevaringsbokser (8 varianter)**
   - **Standardboks** (romdeling, finger-scoop, 45° støttefri etiketthylle)
   - **Eco / Lettvekt** (helt flat innvendig bunn med 45° utsparte føtter — sparer ~45–55 % filament)
   - **Smådel-trau** (åpen skrå forkant)
   - **Verktøy / Bits** (runde eller hex-hull for 1/4"-bits, AA/AAA, 3D-dyser, penner)
   - **Kort & USB** (SD, microSD, USB-A/C, CR2032, kombi eller egendefinert)
   - **Verktøystativ** (stående finner for tang/kabel eller liggende V-vugger for skrutrekkere)
   - **Lokk / Deksel** (løftelist, innfelt fingergrep eller flatt stabelbart lokk)
   - **Solid blokk**

3. **Skuffemoduler (Apotekerbenk)**
   - 3 støttefrie 3D-printbare deler: **kabinett** (*Maks plass*-kompaktmodus eller Gridfinity-ytremål), **uttrekksskuff** med innebygd Gridfinity-baseplate i bunnen, og **separat retro skallhåndtak** med etikettramme (35×15 / 28×12 / 22×10 mm).
   - Live uttrekksglidebryter og 2×2 Apotekerbenk-visning.

4. **Skuffeplanlegger (2D + 3D + BOM)**
   - Plasser bokser og skuffemoduler på et interaktivt 2D-kart med full 3D-forhåndsvisning, filament-/tidsestimat og individuell STL-eksport per del.

5. **Farger, temaer, språk & oppsett**
   - Egen fargevelger per komponent + metallisk shader for håndtak (*Gull*, *Krom*, *Antikk bronse*, *Messing*, *Kobber*, *Børstet stål*, *Matt sort*) og ferdige temaer.
   - **Lys / Mørk modus** og **Norsk (`NO`) / Engelsk (`EN`)** språkvelger.
   - **Import/Eksport (`.JSON`)** for å lagre og gjenopprette komplette design.

## Bruk

Åpne `index.html` direkte i en moderne nettleser (eller publiser repoet via **GitHub Pages** fra `main` / rotmappe).

## Verifisering av CAD-motoren

Kjør geometriske og manifold-tester (44/44 modeller) med Node.js:

```bash
node verify-engine.mjs
```
