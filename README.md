# DSPROAMP / DUODECA — Firmware ESP-IDF v5.x

Portage natif sous **ESP-IDF v5.3.x** (C++17) du firmware DSPROAMP / DUODECA, conçu pour garantir la coexistence simultanée **Bluetooth Audio (A2DP Sink + AVRCP)** et **Contrôle temps réel (BLE Nordic UART Service / SPP)** sans saturation mémoire ni micro-coupure audio.

## Prérequis

- **ESP-IDF v5.3.x** (recommandé via l'installateur officiel Espressif Windows ou l'extension VS Code ESP-IDF).
- Python 3.10+, Git, CMake et Ninja (fournis par l'environnement ESP-IDF).

## Compilation & Flash

Dans un terminal **ESP-IDF PowerShell / CMD** positionné dans ce dossier (`Duodeca V2/firmware_esp32/`) :

```powershell
# 1. Définir la cible (première fois uniquement)
idf.py set-target esp32

# 2. (Optionnel) Sélectionner la variante matérielle (TFT 480x320 ou LCD 16x2) et le pinout I2S
idf.py menuconfig

# 3. Compiler le firmware
idf.py build

# 4. Flasher et ouvrir le moniteur série (adapter COMx)
idf.py -p COM6 flash monitor
```

> **Astuce lecteur réseau (`Z:\`)** : si la compilation sur le partage réseau SMB est lente pour Ninja/CMake, utilisez un répertoire de build local sur `C:\` :
> ```powershell
> idf.py -B C:\Temp\dsproamp_build build
> idf.py -B C:\Temp\dsproamp_build -p COM6 flash monitor
> ```

## Architecture des Composants (`components/`)

| Composant | Rôle | Statut actuel |
| :--- | :--- | :--- |
| `board_hal` | Kconfig, pinout PCB/LCD, bus I2C0/I2C1 thread-safe (`i2c_master`), GPIO T0 & PWM backlight | **Implémenté (Phase 1)** |
| `audio_manager` | Driver I2S0 Master TX 32-bit APLL (`i2s_std`) avec coupure hors BT, sync cadence STM32 | **I2S0 Phase 1 prêt** / Sync Phase 4 |
| `input_manager` | Encodeur rotatif matériel (`pulse_cnt`), boutons anti-rebond, récepteur IR NEC (`rmt_rx`) | **Implémenté (Phase 1)** |
| `display_ui` | Bus SPI2 DMA ST7796 (`spi_master`), tactile XPT2046, thèmes, squelette LCD 16x2 & 13 pages | **SPI/Touch Phase 1 prêts** / UI Phase 6 |
| `adau1701_dsp` | Tables firmware SigmaStudio exactes, pilote I2C `0x34`, chargeur `DDMP v1/v2`, map d'usine DDMP embarquée, copie de la Parameter RAM, table de rôles, biquads RBJ 5.23 & Safeload | **Implémenté (v1.2.0)** |
| `dsp_map` | Format `DDMP v2` (META, DESIGN, rôles avec limite) + CRC-32, stockage Flash double-slot A/B (`dspmap`), NVS `use_flash`, service `DSPMAP:`/`DSPPARAM:`/`CTRL:` (relecture, `UPDATE` sans rechargement, contrôles génériques REC_CTRL mémorisés en NVS, événements `EVT:*`) — le firmware ne modifie jamais une map | **Implémenté (v1.2.0)** |
| `tas5760m_amp` | Pilote double ampli Classe D (`0x6C`, `0x6D`), diagnostic CLKE/OCE/DCE/OTE | Squelette Phase 2 |
| `si5351_clock` | Synthétiseur d'horloge `0x60` (8 MHz STM32, 11.2896 / 12.288 MHz MCLK) | Squelette Phase 2 |
| `bt_subsystem` | Bluedroid Dual Mode : A2DP Sink + RingBuffer 32 Ko, AVRCP 1.6, BLE NUS, SPP | Squelette Phase 3 |
| `config_manager` | Persistance NVS (`dsproamp`), migration complète des clés SPIFFS & defaults usine | Squelette Phase 7 |
| `command_protocol` | Parseur/dispatcher DUODECA CSV (types 1–15), `DUODECA:`, `BTNAME=`, interception `DSPMAP:`/`DSPPARAM:` | **Implémenté (v1.2.0)** |

---

## Table de partitionnement (sans OTA, depuis 2026-12-06)

[`partitions.csv`](partitions.csv) (Flash 4 Mo) : une application `factory`, un coredump et la partition des maps DSP. L'OTA a été supprimée (aucun code OTA n'existait) ; le firmware se met à jour par USB.

```csv
# Name,   Type, SubType,  Offset,   Size,     Flags
nvs,      data, nvs,      0x9000,   0x5000,
factory,  app,  factory,  0x10000,  0x3d0000,
coredump, data, coredump, 0x3e0000, 0x10000,
dspmap,   data, 0x40,     0x3f0000, 0x10000,
```

- **NVS (`0x9000`) et `dspmap` (`0x3f0000`) gardent les adresses de l'ancienne table** : le passage à cette table (flash USB complet : bootloader + table + application) conserve les réglages et les maps enregistrées. Faire tout de même une sauvegarde avant (`esptool read_flash 0 0x400000`).
- **Coredump en flash** (64 Ko, format ELF) : après un plantage, `espcoredump.py info_corefile -c <dump> <firmware.elf>` (ou `idf.py coredump-info`) donne la pile de chaque tâche.
- **`dspmap`** : `0x3f0000`, `0x10000` (**64 Ko**), type `data`, sous-type `0x40`, double slot A/B (`DspMapStore`) :
  - **Slot A** : offset `0x0000` (32 Ko) — **Slot B** : offset `0x8000` (32 Ko).
  - Taille maximale d'une map `DDMP v2` : **32 768 octets** (en-tête 64 octets + payload, double CRC-32 en-tête et payload).
  - Chaque `DSPMAP:SAVE` écrit dans le slot inactif avec un numéro de séquence `seq` incrémenté, efface les 32 Ko cibles, écrit, relit et revérifie les CRC-32, puis positionne `use_flash = 1` dans le namespace NVS `dspmap`.
  - Au démarrage (`DspMapService::load_at_boot()`), si `use_flash == 1` et qu'un slot valide est trouvé, la map flash est chargée dans l'ADAU1701 ; sinon (flash vierge, corruption ou `use_flash == 0`), le firmware bascule automatiquement sur la map d'usine intégrée.

## Sécurité Bluetooth : fenêtre d'appairage

Un **nouvel** appareil (A2DP, SPP, BLE) ne peut s'appairer que pendant **2 minutes après la mise sous tension**, ou après un appui sur **APPAIRER** dans la page Bluetooth de l'écran TFT. Hors fenêtre, l'ampli n'est plus découvrable et refuse les demandes d'appairage ; les appareils déjà appairés se reconnectent normalement. Le SPP exige un lien authentifié et la caractéristique BLE NUS un lien chiffré : un appareil non appairé ne peut envoyer aucune commande.

---

## Protocole `DSPMAP:` & `DSPPARAM:` (Upload sans mode boot & Live Safeload)

Les lignes ASCII (<= 120 caractères, terminées par `\n`) sont acceptées indifféremment sur **UART0** (115200 bauds), **BLE NUS** et **BT SPP**, et la réponse est renvoyée sur le canal d'origine (contrat complet dans [`../docs/06_PROTOCOLE_DSPMAP.md`](../docs/06_PROTOCOLE_DSPMAP.md)) :

- **Transfert & cycle de vie d'une map `DDMP v2` (détails : `docs/06_PROTOCOLE_DSPMAP.md`) (`DSPMAP:`)** :
  - `DSPMAP:BEGIN,<total_len>,<crc32_8hex>` → `DSPMAP:OK,BEGIN,48` (efface un slot flash libre, aucun tampon en RAM, `64 < total_len <= 32768`).
  - `DSPMAP:DATA,<offset_dec>,<hex_bytes>` → `DSPMAP:OK,DATA,<offset_suivant>` (chunks <= 48 octets / 96 hex, idempotence sur le dernier chunk, ou `DSPMAP:ERR,DATA,OFFSET,<attendu>`).
  - `DSPMAP:END` → `DSPMAP:OK,END,<nb_records>,<nb_roles>` (valide longueur, CRC-32 global, CRC-32 en-tête/payload et structure des enregistrements).
  - `DSPMAP:LOAD` → `DSPMAP:OK,LOAD` (essai volatil en RAM DSP : mute TAS5760M, chargement ADAU1701 + table de rôles, réapplication EQ/délais/source/volume analogique, démute).
  - `DSPMAP:SAVE` → `DSPMAP:OK,SAVE,<seq>` (écriture atomique dans le slot flash A/B inactif et `use_flash = 1` en NVS).
  - `DSPMAP:ABORT` → `DSPMAP:OK,ABORT` (annule le transfert en cours).
  - `DSPMAP:DEFAULT` → `DSPMAP:OK,DEFAULT` (`use_flash = 0` en NVS et rechargement immédiat de la map d'usine intégrée).
  - `DSPMAP:INFO` → `DSPMAP:INFO,<builtin|flash|ram>,<nom>,<payload_crc_8hex>,<len>,<seq>,<roles>,<flash_valide_0_1>`.
- **Mise à jour temps réel Safeload (`DSPPARAM:`)** :
  - `DSPPARAM:<addr_4hex>,<mot_8hex>[,<mot2_8hex>...]` (1 à 8 mots 32 bits consécutifs en Parameter RAM `0x0000..0x03FF`, exécutés via `safeload_write` par paquets matériels de 5 mots max) → `DSPPARAM:OK,<addr_4hex>,<n>`.
- **Rôles DSP (`ROLE`)** : `1..18` (`EQ_BAND_1..18`), `32..34` (`DELAY_1..3`), `40` (`SOURCE_MUX`), `48..49` (`VOL_ANALOG_L/R`). Dans une map personnalisée, si un rôle demandé par une commande utilisateur est absent de la table installée, le pilote retourne `ESP_ERR_NOT_SUPPORTED` (journalisé une fois) sans effectuer d'écriture I2C.
