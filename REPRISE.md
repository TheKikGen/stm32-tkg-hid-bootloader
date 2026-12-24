# Note de reprise — stm32-tkg-hid-bootloader

**Dernière mise à jour** : 2026-12-24
**État** : version 3.5 stable, testée sur carte (F1 BluePill), poussée sur `origin/master` (`b8c5cb0`).
**Working tree** : propre, branche `master` à jour avec `origin/master`.

---

## 1. Ce qui a été fait dans cette session

| Commit | Contenu |
| :--- | :--- |
| `d2bfefc` | Release 3.5 : version unifiée F1/F4 (`0x0350`), délais SysTick calibrés `SystemCoreClock` (F1), délai fin de flash hors ISR, validation MSP + reset handler, version device dans `CMD_INFO` octets 3–4, CLI/Web robustes, compat protocole 3.10/3.20 documentée |
| `eec865a` | F4 aligné sur F1 + corrections USB/protocole : `SET_ADDRESS` appliqué (via `USB_SetAddress`, `DCFG.DAD` sur EP0 IN), EP0 IN/OUT configurés 64 o au reset, `rx_len` borné, `SET_REPORT` armé (3 transfers), `CMD_END` flush bloc partiel, `CMD_SIMUL` effectif, `CMD_PAGE_OFFSET` ACK |
| `7960b47` + `7259ac2` | Application **`F1-updater/`** (C bare-metal, liée à `0x08001000`) : écrit le bootloader embarqué à `0x08000000`, CRC32, vérif version, magic word + reset. 15 binaires `F1-updater/updater_binaries/tkg_btl_updater_<cible>.bin` |
| `8a841a8` | Fenêtre double-reset portée à 2 s (F1 + F4, 4×250 ms) ; WebCLI retente `CMD_INFO` pour lire la version, affiche `0x???? (version not readable)` sinon |
| `b8b5287` | Updater : vérification `bcdDevice` relu dans le descripteur USB de l'image écrite (== `0x0350` == image source), clignotement lent (3×300 ms) en cas de succès |
| `e31d602` | `tools/build_all.sh` : F1 + F4 + updaters F1 en une commande |
| `de61ee1` | Suppression des outils legacy : sketch Arduino `tkg_hid_btl_uploader`, `genhid.sh/.bat`, `gencarray.c/.exe` |
| `b08a4e1` | Fusion `GEMINI.md` dans `README.md`, suppression `GEMINI.md` |
| `b8c5cb0` | **Fix updater** : `write_bootloader()` complétait à tort `(size % page_size) != 0` → aucune écriture ; padding dernière page en `0xFF` ; copie `.data` / zéro `.bss` dans `Reset_Handler` |

**Validé sur matériel réel** : mise à jour du bootloader F1 via l'updater (annonce clignotement lent + reboot en mode bootloader), flashage firmware via `tkg-flash`, détection version `0x0350`.

---

## 2. Structure actuelle

```text
├── F1/                 bootloader STM32F10x (15 cibles)
├── F4/                 bootloader STM32F4xx (4 cibles)
├── F1-updater/         appli de mise à jour du bootloader F1 (liée 0x08001000)
│   └── updater_binaries/   15 binaires tkg_btl_updater_<cible>.bin
├── cli/                tkg-flash (Linux/Windows/macOS, v3.5)
├── web/                tkg-hid-webcli.html (WebHID, Release 1.1)
├── tools/              genupdater.sh, build_all.sh
├── doc/                diagramme logique
└── README.md           doc complète (utilisateur + architecture + tests)
```

- **Protocole** : 3.10 (bootloader 3.1, `0x0310`) et 3.20 (3.2 `0x0320`, 3.5 `0x0350`) wire-compatibles ; CLI accepte aussi les bootloaders legacy ≥ 2.4 (`0x0240`) ; Web exige ≥ 3.10.
- **Commande de build complète** : `tools/build_all.sh` (F1 + F4 + updaters, updaters embarquant toujours les `.bin` courants).
- **Contrôles** : `-Wundef` sur F1 et F4, `make clean` robuste, cibles par défaut (`make`).

---

## 3. État connu / points d'attention

### F1
- Taille : 3136–3220 o (< 4 Ko), RAM 4136 o / 8 Ko.
- Mode bootloader via `BKP->DR10 = 0x424C`, double reset (fenêtre 2 s), BOOT1 (PB2), START USB (1,5 s).
- `CMD_INFO` octets 3–4 = version (compatible anciens clients).
- `USB_Init` : pas de timeout sur attente `ISTR_RESET` (risque blocage si bus muet) — **non corrigé**.
- `config.h` : `PB2_LOW` écrit `GPIOA->BRR` au lieu de `GPIOB->BRR` (cible `MIDIPLUS_SMARTPAD`) ; commandes `DISC_*` absentes sur cibles génériques — **non corrigés**.
- `HIDUSB_HandleData` : pas de borne sur `PageData` / adresse (client mal formé) — **non corrigé**.

### F4
- Taille : 3584–3592 o (< 16 Ko), RAM 2656 o.
- **Non testé sur matériel réel** : `SET_ADDRESS`, énumération OTG FS, flash `tkg-flash -info`, `CMD_SIMUL`, `BigJump` (VTOR/MSP).
- L'updater F1 ne concerne pas F4 (mise à jour F4 via ST-Link ou schéma analogue à créer).
- `F4/Src/flash.c` : erreurs Flash non vérifiées (codes retour sans lecture `FLASH_SR`).

### Clients
- CLI : warning (non bloquant) si firmware > taille Flash reportée (cas C8 64K/128K) ; validation vecteur (MSP/Reset/Thumb) ; timeouts bornés ; version device via `CMD_INFO` (fallback bcdDevice).
- WebCLI : version via `CMD_INFO` → `hid.version` → `productName` → `0x???? (version not readable)` ; retry TX layout ; délai 5 ms entre rapports ; warning taille ; pas de `CMD_SIMUL`/`CMD_PAGE_OFFSET` ; validation MSP/Reset/Flash.

---

## 4. Backlog prioritaire

### Priorité haute
1. **Tester F4 sur matériel réel** : énumération USB (après correction `SET_ADDRESS`), `tkg-flash -info`, flash d'une appli, reboot (`NVIC_SystemReset`), double-reset 2 s.
2. **F1 : timeout sur `ISTR_RESET`** dans `USB_Init()` (boucle infinie possible).
3. **F1 : bornage `PageData` / adresse** dans `HIDUSB_HandleData` (pas de garde sur `CurrentPageBytesOffset` ni sur `CurrentPage` vs taille Flash).
4. **F1 : erreurs Flash** : vérifier `FLASH_SR` après effacement/programmation dans `FLASH_WritePage` (F1) et `FLASH_WriteBlock` (F4), timeouts BSY.

### Priorité moyenne
5. **Updater F4** (équivalent de `F1-updater/`, lié à `0x08004000`, écrit `0x08000000` secteur 0) si mise à jour bootloader par USB souhaitée sur F4.
6. **Corriger `PB2_LOW`** (`F1/Src/main.c:120` : `GPIOA->BRR` → `GPIOB->BRR`, cible `TARGET_MIDIPLUS_SMARTPAD`).
7. **CI/CD GitHub Actions** : `tools/build_all.sh` + `cli` (Linux/Windows) + `arm-none-eabi-gcc` ; vérification tailles < 4 Ko / < 16 Ko ; contrôle que chaque updater embarque son `.bin`.
8. **Documentation** : `README.md` couvre tout (l'ancien `GEMINI.md` a été fusionné) ; garder à jour lors des prochains changements.
9. **`F1/Src/hid.c`** : commentaire PID `0xBEFA` (valeur réelle `0xBEBA`), constante `EP_NUM` inutilisée.
10. **`F4/Src/hid.c` / `common.h`** : `CHECK_USER_CODE` F4 accepte SRAM jusqu'à `0x20020000` ; ajuster si F411/F407 ont plus de RAM.

### À ne pas refaire / déjà en place
- Version unifiée 3.5 (`0x0350`), bcdDevice correct, `CMD_INFO` version octets 3–4.
- Compatibilité 3.10/3.20 documentée et alignée CLI/Web.
- Updater F1 validé (padding dernière page, `.data`/`.bss`, CRC32, version, clignotement lent).
- Outils legacy supprimés ; `tools/build_all.sh` + `tools/genupdater.sh` opérationnels.

---

## 5. Commandes utiles

```bash
# Tout construire (F1 + F4 + updaters F1)
tools/build_all.sh

# Bootloaders seuls
(cd F1 && bash make_all.sh)
(cd F4 && bash make_all.sh)

# Updaters F1 seuls (embarquent ../F1/bootloader_only_binaries/tkg_hid_<cible>.bin)
tools/genupdater.sh

# CLI
(cd cli && make && make -f Makefile.win)

# Info device (board en mode bootloader)
./cli/binaries_dist/tkg-flash -info

# Mise à jour bootloader F1 par USB (depuis bootloader existant)
./cli/binaries_dist/tkg-flash F1-updater/updater_binaries/tkg_btl_updater_generic_pc13.bin

# Flash direct ST-Link
st-flash --reset write F1/bootloader_only_binaries/tkg_hid_generic_pc13.bin 0x08000000
```

LED de l'updater : 3 clignotements rapides au démarrage → clignotement lent (3×300 ms) = succès + reboot en bootloader ; clignotement rapide infini = échec (pas de reboot).

### Indications sur carte F1 (BluePill)
- Bootloader PRÉSENT : à `0x08000000`, appli utilisateur à `0x08001000`.
- Entrée bootloader : double reset (fenêtre 2 s après reset), BOOT1 haut, magic word, ou `tkg-flash`.
- Mise à jour bootloader : flasher `F1-updater/updater_binaries/tkg_btl_updater_<cible>.bin` depuis le bootloader existant, attendre clignotement lent puis reboot → `tkg-flash -info` doit afficher `Device bootloader ver. : 0350`.
