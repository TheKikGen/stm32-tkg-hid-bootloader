# STM32 TKG-HID Bootloader — Architecture & Guide de Reprise du Projet

Ce document sert de référence technique et de guide d'instructions pour la maintenance, la compilation, les tests et l'évolution du projet **stm32-tkg-hid-bootloader**.

---

## 1. Vue d'ensemble du projet

Ce projet fournit un bootloader USB HID **ultra-léger, sans pilote (driverless)** pour microcontrôleurs STM32 :
- **Famille STM32F10x** (Cortex-M3, ex: BluePill, Maple Mini, interfaces USB Midi).
- **Famille STM32F4xx** (Cortex-M4F, ex: BlackPill F401/F411, STM32F4-Discovery F407).
- **Client CLI en ligne de commande** (`tkg-flash`) sous Linux, Windows et macOS.
- **Client Web local/en ligne** (`tkg-hid-webcli.html`) utilisant l'API standard WebHID du navigateur.

### Identifiants USB
- **VID** : `0x1209` (pid.codes open-source USB VID)
- **PID** : `0xBEBA`
- **Classe** : HID générique (Report ID 0, 64 octets OUT, 8 octets IN)

---

## 2. Structure de l'arborescence

```text
stm32-tkg-hid-bootloader/
├── F1/                               # Implémentation STM32F10x (Cortex-M3)
│   ├── CMSIS/                        # CMSIS Core et Device ST STM32F10x
│   ├── Inc/                          # Headers F1 (common.h, config.h, flash.h, hid.h, usb.h)
│   ├── Src/                          # Sources F1 (main.c, flash.c, hid.c, usb.c)
│   ├── bootloader_only_binaries/     # 15 binaires précompilés F1 (3 Ko chacun)
│   ├── Makefile                      # Makefile modulaire F1
│   ├── STM32F103C8T6.ld              # Linker script F1 (4 Ko Flash à 0x08000000)
│   └── make_all.sh                   # Script de compilation de toutes les cibles F1
├── F4/                               # Implémentation STM32F4xx (Cortex-M4F)
│   ├── CMSIS/                        # CMSIS Core et Device ST STM32F4xx
│   ├── Inc/                          # Headers F4 (common.h, config.h, flash.h, hid.h, usb.h)
│   ├── Src/                          # Sources F4 (main.c, flash.c, hid.c, usb.c)
│   ├── bootloader_only_binaries/     # Binaires précompilés F4 (3.4 Ko chacun)
│   ├── Makefile                      # Makefile modulaire F4
│   ├── STM32F401.ld                  # Linker script F4 (16 Ko Flash Secteur 0)
│   └── make_all.sh                   # Script de compilation de toutes les cibles F4
├── cli/                              # Outil de flashage en ligne de commande
│   ├── hidapi/                       # Bibliothèque multiplateforme hidapi
│   ├── binaries_dist/                # Exécutables générés (Linux & Windows)
│   ├── tkg-flash.c                   # Source du CLI (100% HID pur, sans série)
│   ├── Makefile                      # Makefile Linux / macOS / Windows
│   ├── Makefile.linux                # Makefile dédié Linux (libusb ou libudev)
│   └── Makefile.win                  # Makefile cross-compilation MinGW Windows
├── web/                              # Web Firmware Updater
│   └── tkg-hid-webcli.html           # Interface WebHID HTML/JS autonome
├── F1-updater/                       # Application C de mise à jour du bootloader F1
│   ├── Inc/                          # updater.h, config.h (LED par cible)
│   ├── Src/main.c                    # Écrit le bootloader embarqué à 0x08000000 + reset magique
│   ├── STM32F103C8T6_updater.ld      # Linker script lié à 0x08001000
│   ├── Makefile                      # BTL_TARGET=generic_pc13 (embarque le .bin)
│   └── updater_binaries/             # 15 binaires tkg_btl_updater_<cible>.bin
├── tools/                            # Outils complémentaires
│   ├── tkg_hid_btl_uploader/         # Ancien sketch Arduino (legacy)
│   ├── genupdater.sh                 # Construit tous les updaters F1
│   ├── build_all.sh                  # F1 + F4 + headers uploader + updaters F1
│   ├── gencarray.c                   # Générateur de tableaux C
│   └── genhid.sh                     # Script de mise à jour des headers binaires
├── README.md                         # Documentation publique utilisateur
└── GEMINI.md                         # Guide d'architecture et de reprise technique
```

---

## 3. Architecture Technique & Choix de Conception

### A. Gestion du bus USB et Soft-Disconnect (Fiabilisation)
* **Problématique résolue** : L'hôte USB ne détectait pas toujours le reset du MCU quand le pull-up 1.5 kΩ restait sous tension (ex: BluePill).
* **Solution STM32F1** :
  * Dans `USB_Shutdown()`, PA12 (D+) est forcée activement à 0V en sortie Push-Pull 50 MHz pendant 25 ms, générant un reset de ligne physique (SE0).
  * Dans `USB_Init()`, PA11 et PA12 sont configurées en *Input Floating* (`GPIO_CRH_CNF_0`), conformément aux spécifications du transceiver ST RM0008.
  * Les requêtes HID de classe (`SET_IDLE` 0x0A, `SET_PROTOCOL` 0x0B) et `CLEAR_FEATURE` sont acquittées par un ZLP pour satisfaire les drivers d'hôtes Windows/macOS.
  * L'attente `ISTR_RESET` est protégée par un timeout de sécurité.
* **Solution STM32F4** :
  * Le contrôleur `USB_OTG_FS` (Synopsys DWC2) dispose d'un pull-up 1.5 kΩ interne piloté logiciellement via le registre `DCTL.SDIS`.
  * Déconnexion logicielle native : `USB_OTG_FS_DEV->DCTL |= USB_OTG_DCTL_SDIS`.
  * Reconnexion : `USB_OTG_FS_DEV->DCTL &= ~USB_OTG_DCTL_SDIS`.
  * Broches PA11 et PA12 configurées en fonction alternative AF10 (`OTG_FS`).
  * Alimentation du transceiver et neutralisation de la détection VBUS matérielle (`GCCFG.NOVBUSSENS`) pour fonctionner sur les cartes sans broche VBUS câblée.

### B. Gestion de la mémoire Flash
| Paramètre | STM32F1 | STM32F4 |
| :--- | :--- | :--- |
| **Organisation Flash** | Pages uniformes (1 Ko ou 2 Ko) | Secteurs asymétriques (S0-S3: 16 Ko, S4: 64 Ko, S5+: 128 Ko) |
| **Zone Bootloader** | 4 Ko (`0x08000000` - `0x08000FFF`) | 16 Ko (`0x08000000` - `0x08003FFF` = Secteur 0) |
| **Zone Application (`USER_ADDR`)** | `0x08001000` | `0x08004000` (Secteur 1) |
| **Mode d'écriture** | Demi-mot 16 bits (`FLASH_CR_PG`) | Mot 32 bits (`FLASH_CR_PG` + `FLASH_CR_PSIZE_1`) |
| **Effacement** | Par page (`FLASH_CR_PER`) | Par secteur (`FLASH_CR_SER` + numéro de secteur) |

### C. Protocole de communication HID
1. **Host -> Bootloader** : Rapports de 64 octets émis par l'hôte en `SET_REPORT` sur **EP0 OUT**.
2. **Bootloader -> Host** : Réponses et acquittements de 8 octets émis par le bootloader sur **EP1 IN**.
3. **Commandes** :
   * Signature de tête : `'B', 'T', 'L', 'D', 'C', 'M', 'D', 2`
   * `CMD_START` (0) : Démarre la session de flashage, réinitialise les compteurs et le checksum XOR.
   * `CMD_END` (1) : Termine le flashage, retourne le checksum calculé, déclenche le redémarrage.
   * `CMD_ACK` (2) : Acquittement renvoyé par le bootloader après chaque bloc de 1024 octets.
   * `CMD_INFO` (3) : Retourne la taille Flash (en Ko), l'offset de bloc (`16` pour F4 -> `0x08004000`, `4` pour F1 -> `0x08001000`).
   * `CMD_PAGE_OFFSET` (4) : Permet de décaler l'adresse de base.
   * `CMD_SIMUL` (5) : Mode simulation (calcul du checksum sans écriture en Flash).

### D. Conditions d'entrée dans le Bootloader
Le bootloader prend la main si l'une des conditions suivantes est remplie :
1. Aucune application valide n'est présente à `USER_ADDR` (contrôle du pointeur initial de pile MSP).
2. Présence du mot magique `0x424C` (`MAGIC_WORD1`) dans le registre de sauvegarde :
   * F1 : `BKP->DR10`
   * F4 : `RTC->BKP0R`
3. Double-clic sur le bouton Reset : le bootloader arme temporairement le mot magique pendant la phase de 3 clignotements lents de la LED au démarrage. Si un second reset survient pendant cet intervalle, le bootloader démarre.
4. Jumper BOOT1 à l'état HAUT.
5. Commande `CMD_START` reçue sur le port USB pendant la fenêtre d'écoute de 1,5 seconde.

---

## 4. Instructions de Compilation

### Prérequis (sur hôte Linux Ubuntu/Debian) :
```bash
sudo apt-get update
sudo apt-get install -y gcc-arm-none-eabi build-essential libusb-1.0-0-dev mingw-w64
```

### Compiler les bootloaders STM32F1 :
```bash
cd /home/franck/rea-work/stm32-tkg-hid-bootloader/F1
bash make_all.sh
# Pour compiler une seule cible (ex: BluePill PC13) :
make generic-pc13
```

### Compiler les bootloaders STM32F4 :
```bash
cd /home/franck/rea-work/stm32-tkg-hid-bootloader/F4
bash make_all.sh
# Pour compiler une seule cible :
make blackpill-f401    # BlackPill STM32F401CC (LED PC13, HSE 25MHz)
make blackpill-f411    # BlackPill STM32F411CE (LED PC13, HSE 25MHz)
make discovery-f407    # STM32F4-Discovery F407VG (LED PD12, HSE 8MHz)
make generic-pa1       # Cible générique F4 (LED PA1, HSE 25MHz)
```

### Compiler le CLI `tkg-flash` :
```bash
cd /home/franck/rea-work/stm32-tkg-hid-bootloader/cli
make clean
make                  # Produit binaries_dist/tkg-flash (Linux)
make -f Makefile.win  # Produit binaries_dist/tkg-flash.exe (Windows)
```

---

## 5. Guide de Test et de Validation sur Matériel Réel

### Étape 1 : Programmer le Bootloader via ST-Link / SWD
* **STM32F103 (BluePill)** :
  ```bash
  st-flash write F1/bootloader_only_binaries/tkg_hid_generic_pc13.bin 0x08000000
  ```
* **STM32F401 / STM32F411 (BlackPill)** :
  ```bash
  st-flash write F4/bootloader_only_binaries/tkg_hid_blackpill_f401.bin 0x08000000
  # ou pour F411 :
  st-flash write F4/bootloader_only_binaries/tkg_hid_blackpill_f411.bin 0x08000000
  ```

### Étape 2 : Vérification de la détection USB
Connecter la carte en USB au PC :
1. La LED clignote 3 fois lentement.
2. Sans firmware utilisateur, la carte reste en mode bootloader (clignotement rapide).
3. Vérifier avec `lsusb` sous Linux :
   ```bash
   lsusb -d 1209:beba
   # Devrait afficher : Bus ... Device ...: ID 1209:beba Generic HID device (TKGL BTL)
   ```
4. Vérifier avec le CLI :
   ```bash
   ./cli/binaries_dist/tkg-flash -info
   ```
   Doit afficher les informations rapportées par le MCU (version 0350, taille mémoire, offset et adresse de base).

### Étape 3 : Flashage d'une application de test
* **Test en simulation (sans écriture Flash)** :
  ```bash
  ./cli/binaries_dist/tkg-flash mon_application.bin -sim
  ```
* **Flashage réel** :
  ```bash
  ./cli/binaries_dist/tkg-flash mon_application.bin -w=15
  ```
* **Flashage via le Web Updater** :
  Ouvrir `web/tkg-hid-webcli.html` dans Chrome/Edge, cliquer sur "Authorize / Scan", sélectionner le périphérique `TKGL BTL`, puis glisser-déposer le fichier `.bin`.

---

## 6. Configuration des Applications Utilisateur

Toute application destinée à être chargée par ce bootloader doit être configurée avec l'adresse d'origine Flash correspondante :

### Pour STM32F1 :
* Linker Script : `FLASH (rx) : ORIGIN = 0x08001000, LENGTH = <Taille_Flash> - 4K`
* Initialisation dans `main()` :
  ```c
  SCB->VTOR = 0x08001000;
  ```

### Pour STM32F4 :
* Linker Script : `FLASH (rx) : ORIGIN = 0x08004000, LENGTH = <Taille_Flash> - 16K`
* Initialisation dans `main()` :
  ```c
  SCB->VTOR = 0x08004000;
  ```

---

## 7. Feuille de Route / Backlog pour la suite

1. **Tests physiques sur banc de test** :
   - Tester l'énumération à chaud / déconnexion sur hub USB 2.0 et USB 3.0.
   - Valider le comportement du double-reset sur cartes BlackPill réelles.
2. **Ajout éventuel de nouvelles cibles F4** :
   - Cibles à quartz spécifique (ex: quartz 12 MHz ou 16 MHz sur certaines cartes personnalisées en ajustant les diviseurs PLL dans `main.c`).
   - Cibles avec double LED ou bouton utilisateur dédié à l'entrée bootloader.
3. **Intégration CI/CD** :
   - Ajout d'une GitHub Action pour compiler automatiquement toutes les cibles F1 et F4 et les binaires CLI Linux/Windows à chaque commit ou tag de release.
