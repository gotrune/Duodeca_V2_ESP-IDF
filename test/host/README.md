# Banc de parité appli / firmware (PC)

`fw_parity.cpp` appelle les conversions réelles du firmware (`biquad_calculator.cpp`, `ctrl_table.cpp`, `filter_codec.cpp`, `dspmap_format.cpp`), compilées sur le PC avec les substituts d'en-têtes ESP-IDF de `stubs/` (types seulement).

Lancé par `Python/tests/test_firmware_parity.py` (et `test_filter_controls.py`) : le test compile le banc avec `g++` (WinLibs) et compare chaque mot 5.23 à la référence Python. Il est sauté si aucun compilateur C++ n'est trouvé.

# Simulateur du service des maps (PC)

`map_sim.cpp` compile le vrai code de `components/dsp_map` (réception `DSPMAP`, stockage flash A/B, écran, contrôles) avec les substituts de `sim/` : flash NOR simulée, NVS en mémoire, faux DSP. La mémoire de l'ESP32 n'est pas limitée : seul l'essai sur l'ampli vérifie ce point.

Lancé par `Python/tests/test_map_zoo.py` avec les douze maps de `Python/tools/map_zoo.py`. Les mêmes maps s'envoient à l'ampli réel par `Python/tools/hw_map_zoo.py --port COMx`.

# Banc de rendu de l'écran TFT (PC)

`banc_rendu/run.py` compile les vraies pages de `components/display_ui` sur le PC (TFT en mémoire, services simulés dans `banc_rendu/fake/`, générés par le script), joue des touchers, vérifie que le rendu partiel est identique au rendu complet et produit `rendu_o.png` / `rendu_c.png` (thèmes Obsidian / Classic). Lancer après chaque changement de l'écran : `python run.py` (g++ WinLibs, Pillow). Les fichiers générés sont ignorés par git.
