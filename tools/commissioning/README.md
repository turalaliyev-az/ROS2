# Robotun istismara verilmə (commissioning) alətləri

Mühərrik, odometriya və naviqasiya yoxlamaları üçün. ROS paketi deyil, colcon bu qovluğa
toxunmur. Qeydlər `logs/` qovluğuna yazılır (git-ə düşmür).

| Alət | Servis | Nə edir |
|---|---|---|
| `verify_decoding.py <imp_sol> <imp_sağ>` | **dayandırılmalı** | sabit PWM ilə qısa dönmə; enkoder dekodlamasını giroskopla yoxlayır (sürət dövrəsi işə düşmədən) |
| `speed_step.py <m/s> [m]` | **dayandırılmalı** | ESP32-yə birbaşa sürət əmri, hər təkərin sürət profili ~100 Hz |
| `debug_step.py <m/s> [m]` | **dayandırılmalı** | eyni, üstəlik firmware tənzimləyicisinin daxili vəziyyəti (hədəf, ölçülən, PWM, təkan, inteqral) |
| `direction_check.py` | işləyir | 0.3 m irəli; "irəli"ni enkoder, kamera və lidarla yoxlayır |
| `ground_test.py rotate/straight ...` | işləyir | yerində dönmə / düz gediş, enkoder + giroskop + lidar |
| `calibrate_odometry.py [m]` | işləyir | lidar skan uyğunlaşdırması (ICP) ilə təkər diametri, iz, sol/sağ fərqi |
| `calibrate_odometry.py --offset` | işləyir | 2 × 180° dönmə ilə lidarın dönmə mərkəzinə görə yeri |
| `camera_check.py` | işləyir | kameranın yerini lidarla müqayisə (divara 1–3 m baxaraq) |
| `loc_check.py` | işləyir | robot xəritədə lokalizasiya olunubmu (skan divarlara düşürmü) |
| `global_localize.py [--dry-run]` | işləyir | robotun xəritədəki yerini yalnız skanla tapır və AMCL-ə verir (veb server bunu özü də edir, aşağıya bax) |
| `nav_test.py` | işləyir | qəbul testi: A (2–3 m), B (5–9 m), başlanğıca qayıtma, veb server üzərindən |
| `nav_monitor.py [dəq]` | işləyir | hədəfləri izləyir: nəticə, müddət, xəta, sürət, bərpa, collision monitor, nasazlıq |
| `breakaway/breakaway [--dry] [--rounds N]` (C++, `make -C breakaway`) | **dayandırılmalı** | hər təkərin yerindən tərpənmə gücü: raw PWM saniyədə 100 artır, təkər 4 impuls gedən kimi o PWM yazılır; tək sol, tək sağ, ikisi birlikdə, irəli/geri; 900-də tərpənməyən təkər bir daha sürülmür; `logs/breakaway.jsonl` |
| `firmware_sim/` | — | firmware-in real C sürət tənzimləyicisini sürtünmə modeli ilə kompüterdə sınayır |

"İşləyir" olan alətlər əmrləri collision monitor üzərindən göndərir, yəni lidar qoruması aktivdir.
"Dayandırılmalı" olanlar üçün `systemctl --user stop rover` lazımdır və **lidar qoruması yoxdur**:
robotun qarşısı və arxası boş olmalıdır.

## İki təkərli platforma: yekun (2026-10-16)

- **Profil:** `diff2`, platforma 0.50 × 0.45 m, təkər ⌀13.94 sm (ICP), iz 0.555 m, kinematik
  iz 0.5443 m (`turn_slip_factor` 0.9807), 148/146 impuls/dövr (4×), ötürücü 180° fırladılıb
  (`reversed: true`), lidar x +0.179 m, y −0.018 m (2 × 180° ilə ölçülüb). 2026-12-18-dən
  `reversed` yoxdur: ölçülər ötürücüyə nisbətəndir, robotun önü kameranın baxdığı tərəfdir
  (köhnə `reversed: true` faylı yüklənəndə özü çevrilir).
- **Firmware** (`~/Documents/PlatformIO/Projects/ROS2_DRIVER`, nüsxələr `~/.rover/backups/firmware/`):
  - 4× kvadratur dekodlama;
  - hər təkər üçün feedforward (sol 215, sağ 270, yuxarı sürətdə 150 + 0.4·imp/s), güclü P (2.0);
  - kiçik və yalnız hədəfə yaxın işləyən inteqral;
  - qopma təkanı və ilişərkən inteqralın dondurulması;
  - sürət aşma qoruması, PWM limiti 950;
  - kalibrləmə (`0xCC 0x35`) və diaqnostika (`0xCC 0x36`) çərçivələri.
- **Yerdə sürət izləmə:** 0.1 m/s → 0.10–0.11, 0.15 → 0.16–0.19, 0.3 → 0.33–0.36 m/s, ilişmə yoxdur,
  0.15 m/s-dən 2 sm-də dayanır.
- **Proqram:**
  - motor_bridge ötürücü nasazlığı monitoru (`/drive/fault`);
  - veb serverdə hədəf yoxlaması, tək thread-li executor (CPU ~90% → ~0%);
  - RPP `max_angular_accel` 3.0.
- **Naviqasiya qəbul testi:** 3/3 hədəf, mövqe xətası 6–12 sm.
- **Avtomatik lokalizasiya** (`rover_web/scan_match.py`): naviqasiya hər başlayanda veb server
  lidar skanını bütün xəritədə axtarır (~6 s, rejim "mövqe yoxlanılır…"). Saxlanmış mövqe yalnız
  bir-birinə oxşayan yerlər arasında seçim üçündür: köhnəlmiş mövqe yanlış yeri "təsdiqləyə"
  bilməz. "Mövqeyi tap" düyməsi də əvvəlcə skanla axtarır, tapmasa yerində dönür. Sınaq: saxlanmış
  mövqe 1.2 m / 40° səhv qoyuldu → düzgün yer tapıldı (2 sm, divara düşən 76%).
- **Servis:** `KillMode=mixed` (SIGINT yalnız `ros2 launch`-a; əvvəl düyünlər onu iki dəfə alıb
  təmizlənmə ortasında ölürdü).
- **Açıq:** kameranın yeri yoxlanmayıb (açıq ərazidə divar azdır). Bu, insan və masa aşkarlamasına
  təsir edir, naviqasiyaya yox.

## Firmware v6: lövhənin öz təhlükəsizliyi (2026-11-24)

Səbəb: 24 noyabrda sol təkərin mühərriki boş kontakt üzündən enerji almırdı. Firmware bunu
görmürdü, robotu yalnız PC-dəki `motor_bridge` 1.5 s-dən sonra dayandırırdı.

- **Quruluş:** sürət dövrəsi və nasazlıq monitoru `src/drive_ctrl.c`-dədir (ESP-IDF-siz, təmiz C).
  - `control_task`: 50 Hz, ən yüksək prioritet, yalnız mühərriklər.
  - `imu_task`: ayrıca; I2C ilişsə özünü yenidən qurur, mühərriklər gözləmir.
  - `telemetry_task`: 100 Hz.
- **Nasazlıqlar:** lövhə bunları özü tutur. İkisini də dayandırır, əmrlər 0.5 s sıfır olana qədər
  saxlayır.

  | Kod | Nasazlıq | Nə vaxt |
  |---|---|---|
  | 1 | STALL | əmr var, 1.5 s enkoder impulsu yoxdur (enerji yox, ilişib, enkoder ölüb) |
  | 2 | REVERSE | təkər əmrin əksinə 15 impuls (~4 sm) fırlandı: naqillər yerini dəyişib |
  | 3 | OVERSPEED | əmrdən 2 qat çox, 2.37 m/s-dən çox, ya da dayanmalı ikən 0.9 m/s; sürücülər söndürülür |
  | 4 | ENCODER_GYRO | gövdə dönür, enkoderlər göstərmir: enkoder ölüb |
  | 5 | CONTROL_TIMEOUT | idarə dövrü 100 ms işləmədi: təhlükəsizlik taymeri sürücüləri söndürür |

- **Əlavə qoruma:**
  - Təkər ilişəndə təkan 650 PWM ilə məhdudlaşır.
  - IMU yoxdursa, 650-də 0.5 s tərpənməyən təkər də STALL sayılır.
  - Task watchdog asılmış taskda lövhəni 2 s-də yenidən başladır.
  - Açılışda EN pinləri əvvəlcə 0-a qoyulur.
- **Status kadrı** `0xAA 0x57`, 10 Hz:
  - versiya;
  - son yenidən başlama səbəbi (məsələn, `brown-out`);
  - nasazlıq və sayğaclar.

  `motor_bridge` onu oxuyur, `/drive/status`-a yazır, lövhənin nasazlığını `/drive/fault` ilə
  panelə ötürür. Panel hər nasazlıq növü üçün öz mesajını göstərir.
- **Testlər:** firmware qovluğunda `test_host/run.sh`. Eyni C kodu sürtünmə modelinə və
  nasazlıqlara qarşı sınanır: normal sürüş, enerjisiz mühərrik, ölü enkoder, yeri dəyişmiş
  naqillər, öz-özünə işləyən sürücü, latch.
- **Ehtiyat nüsxə:** `~/.rover/backups/firmware/*2026-11-24_v6_safety*`. v5-ə qayıtmaq üçün
  `firmware.2026-10-16_two_wheel_v5_tuned.bin`.

### v6.1: yük altında başlanğıc (2026-11-24)

Robotun üstünə yük qoyulanda robotun sol təkəri yerindən tərpənmirdi. Səbəb: təkan +180 PWM-dən,
ümumi güc isə 650-dən yuxarı qalxmırdı. İndi:

- **Tərpənənə qədər artır.** İlişmiş təkərə güc 600 PWM/s ilə artır, tavan IMU varsa 850, yoxdursa
  650-dir. İlk impulsda əlavə təkan götürülür.
- **Öyrənir.** Təkəri tərpədən PWM hər təkər və istiqamət üçün yadda saxlanılır. Növbəti başlanğıc
  onun 90%-inə qədər 1500 PWM/s ilə qalxır, sonra yavaş artır. Yük götürülsə, təkər yolda daha
  aşağı güclə tərpənir və yeni dəyər öyrənilir.
- **Yuvarlanma yükü.** Təkər uzun müddət (1 s) hədəfdən çox yavaş fırlanırsa, bazadakı güc
  60 PWM/s artır. Tərpəndikdən sonra yenidən ilişirsə, dərhal +30 artır. Ən çox +250 ola bilər,
  sürət çox olanda azalır.
- **STALL** artıq "tavana çatdı, 0.5 s orada qaldı və yenə tərpənmədi" deməkdir; 3 s heç impuls
  olmasa da STALL verilir. Panel PWM-i yazır: "PWM 850 gücündə belə tərpənmədi".
- **`0xAA 0x58`** kadrı (2 Hz): öyrənilən başlanğıc PWM-ləri, yük əlavəsi, tavan. `motor_bridge` bunu
  robotun öz istiqamətlərinə çevirib `/drive/status`-a yazır, dəyər 80+ PWM dəyişəndə loqa yazır.
  v6.1 lövhədə bridge-in öz ilişmə yoxlaması 3.5 s-ə uzanır və ikinci qat olaraq qalır.
- **Testlər:** 46 ssenari, o cümlədən yüklü başlanğıc, dayan-başla öyrənmə, yükün götürülməsi
  və gücü çatmayan yük.

## ROS2 tərəfi: istismar qorumaları (2026-11-25)

- **Hərəkət bloku** (`rover_web/readiness.py`). Təhlükəsizlik girişlərindən biri yoxdursa, avtonom
  tapşırıq (masa, marşrut, ev, avtonom kəşf) **qəbul edilmir** və səbəbi panelə yazılır:
  - ESP32 telemetriyası;
  - lidar;
  - insan tanıma;
  - ötürücü nasazlığı;
  - lokalizasiya.

  Tapşırıq gedərkən təhlükəsizlik girişi 3 s yoxa çıxsa, tapşırıq **ləğv olunur**. Robot giriş
  qayıdanda özbaşına yola düşmür, operator tapşırığı yenidən verməlidir. Bu vaxt panel qırmızı
  bannerdə səbəbi göstərir.
- **Hadisə jurnalı** ("qara qutu", `rover_web/eventlog.py`): `~/.rover/journal/YYYY-MM-DD.jsonl`.
  - Yazılanlar: hər hadisə, hər əmr (joystik axınından başqa), ötürücü nasazlıqları, firmware
    versiyası və yenidən başlama səbəbi, açılış və dayanma, yanlış giriş açarları.
  - 90 gün saxlanılır, gündə ən çox 20 MB.
  - Panel → Ayarlar → Sistem → "Bugünkü jurnalı yüklə".
- **Versiyalar.**
  - Proqram versiyası `git describe` ilə götürülür. `-dirty` commit olunmamış dəyişiklik deməkdir.
  - Firmware versiyası, Python mühitinin vəziyyəti.
  - Hamısı açılışda loqa və jurnala yazılır, paneldə görünür.
- **Robotun öz Python mühiti.** Servis `PYTHONUSERBASE=~/.rover/python` ilə işləyir. Başqa işlər
  üçün edilən `pip install --user` (`~/.local`) robotu artıq dəyişmir.
  - Versiyalar `src/rover_web/config/python.lock`-dadır. Uyğunsuzluq olsa, panel açılışda xəta
    göstərir.
  - Dəyişiklik yalnız `tools/python_env/robot_pip.sh` ilə edilir: `install --user ...`, sonra
    `freeze`, sonra `tools/check_all.sh`.
- **Panel girişi.**
  - Açar sabit zamanlı müqayisə ilə yoxlanılır.
  - Bir ünvandan 5 dəqiqədə 10 yanlış açar gəlsə, həmin ünvan bloklanır.
  - Başqa saytdan açılan WebSocket rədd edilir.
  - `Referrer-Policy: no-referrer` (açar URL-dən sızmasın), `X-Frame-Options`, `nosniff`.
- **Buraxılış yoxlaması:** `tools/check_all.sh [--sim]` bunları robotun Python mühitində işlədir:
  - build və bütün testlər (lint daxil);
  - Python kilid faylı;
  - firmware host testləri;
  - `--sim` ilə 10 ssenarili simulyasiya.

  Robota yeni versiya yalnız hamısı keçəndə qoyulur.

### v6.2: firmware analizi (2026-11-25)

Kod sətir-sətir yoxlandı. cppcheck, `gcc -fanalyzer` və ASan/UBSan (indi `test_host/run.sh`-ın
hissəsidir) əlavə xəta tapmadı. Tapılıb düzəldilənlər:

| Problem | Əvvəl | İndi |
|---|---|---|
| Hər iki enkoder eyni anda sönür (ortaq qida) | 2.3 m/s, 1.4 m yol | akselerometr görür: **ENCODER_ACCEL** (kod 6), ~0.2 s, ~12 sm |
| Yavaş əmr + ölü enkoder + IMU yoxdur | heç dayanmırdı | STALL ~1.9 s-də |
| XOR-dan keçən xətalı əmr kadrı | 0.1 → 0.96 m/s sıçrayış | lövhədə təkər sürətlənməsi ≤ 2 m/s², ən çox 0.24 m/s |
| Tip baytında 1 bit xətası (0x34→0x35, XOR onu yoxlamır) | sürət kadrı PWM kimi icra olunurdu | 0x35 yalnız ardıcıl 2 kadrdan sonra qəbul olunur |
| Təhlükəsizlik taymeri iki nüvə arasında yarış | sürücüləri təsadüfən söndürə bilərdi | işarəli müqayisə (`heartbeat_stale`), test edilib |
| Taymer sürücüləri söndürəndə nasazlıq artıq vardısa | sürücülər bir daha yanmırdı | EN hər dövrdə yazılır; CONTROL_TIMEOUT köhnə nasazlığı əvəz edir |
| IMU yolda yenidən qurulanda | giroskop bias-ı hərəkətdə ölçülürdü | yalnız robot dayanıbsa |
| Bias ölçmə gecikməsi `pdMS_TO_TICKS(5)` | 100 Hz-də 0 tick: eyni nümunələr ~80 ms | 50 nümunə × 10 ms |
| Task yaradıla bilməsə | lövhə "sağlam" görünürdü | `abort()`, yenidən başlama, səbəb PC-yə |
| Əmr kəsiləndə kalibrləmə rejimi | açıq qalırdı | söndürülür |

İki təkər eyni anda ilişəndə güc 850-yə yalnız akselerometr işləyəndə qalxa bilər, işləmirsə 650-dir.
`motor_bridge`: kod 6 tanınır; 49.7 günlük uptime dövrü yenidən başlama sayılmır; IMU məlumatı
yalnız lövhə "IMU işləyir" deyəndə dərc olunur. Testlər: firmware 60, ROS 184.

### v6.3: səssiz enkoder (2026-11-25, yüklə sınaq)

İlk yüklü sınaqda (v6.2, 0.1 m/s irəli, `load_test.py`) robotun **sağ təkərinin enkoderi heç
saymadı** (sürücünün "sol" kanalı). Firmware təkəri "ilişib" sayıb gücü artırdı (PWM 756), təkər
fırlandı və robot sol təkər ətrafında döndü. Ümumi enkoder/giroskop yoxlaması (0.4 rad/s, 0.3 s)
0.94 s-də işə düşdü: o ana qədər ~27°, tam dayanana qədər ~56° dönmə.

v6.3: tick verməyən təkərin əmri gövdəni hansı tərəfə döndərirsə və gövdə enkoderlərin
göstərdiyindən 0.06 rad (~3.4°, həmin təkərin ~3 sm yolu; işlək enkoder ~11 tick sayardı) artıq
o tərəfə dönürsə, **ENCODER_GYRO** həmin təkərin adı ilə verilir. Giroskopun dayanma ofseti
robot dayananda çıxılır. Model (eyni hadisə): 0.32 m yol, 37–49° → **~5 sm, ~5°**. Yanlış
nasazlıq olmaması üçün əlavə hallar: yüklə yerində dönmə, qövs, qeyri-bərabər yük, küylü
giroskop, giroskop ofseti, dayan-başla. Panel nasazlıqda təkərin adını çəkir. Testlər: firmware 71,
ROS 185.

Alətlər: `esp_status.py` (robotu tərpətmədən lövhənin vəziyyəti), `load_test.py` (yüklə
dayan-başla sınağı, nəticə `logs/load_test.jsonl`).

Sınaq (v6.3, sağ enkoder konnektoru düzəldildikdən sonra, yüklə, 3 × 3 s, 0.1 m/s irəli):
**nasazlıq yoxdur**, hər başlanğıcda təkərlər 0.14–0.18 s-də tərpəndi; hər iki enkoder sayır (hər
gedişdə ~34 sm). Qalanlar: tərpənən kimi ~0.5 s ərzində 0.18–0.24 m/s-ə sıçrayış; robotun sol
təkəri (sol başlanğıc PWM 427, sağ ~230) tərəddüd edir: bir an ilişir, sonra hədəfdən sürətli
fırlanır → 1 m-də −8° dönmə. Sol təkərin mexaniki sürtünməsi yoxlanmalıdır.

## Naviqasiya: ilişmə bərpası, 3D maneələr, xəritə dəyişiklikləri (2026-11-25)

Səbəb: 13:15–13:35 işində 7 ötürücü nasazlığı (hamısı robotun sol təkəri, 850 PWM-də belə
tərpənmədi; başlanğıc PWM 427 → 850, yuvarlanma yükü +250: təkərin mexanikası/kontaktı
yoxlanmalıdır), hər dəfə missiya ləğv olunurdu; veb server nasazlıq mesajında çökürdü (panel
xəta göstərmirdi); lidar kameranın gördüyü alçaq maneələri xəritə qatından silirdi.

- **3D maneə qatı** (`VoxelLayer`, 0.1 m × 16): lidarın şüası (0.25 m) yalnız öz hündürlüyünü
  təmizləyir, kameranın gördüyü alçaq qutu kamera onu görməyəndə də (robotun önündəki ~0.6 m)
  qalır. Kameranın döşəmə nöqtələri yalnız təmizləyir (götürülmüş maneə silinir). Kamera
  toqquşma monitorunun `FootprintApproach` zonasına da qoşulub (alçaq qutu qarşısında yavaşlayır).
  Profil: `camera.enabled` (simulyatorda söndürülüb).
- **Təkər ilişəndə bərpa** (`rover_web/stall_recovery.py`): STALL olanda missiya saxlanır,
  təkərin qarşısındakı yer maneə kimi qeyd olunur (`/perception/bump`), nasazlıq keçəndən sonra
  robot 0.2 m geri çəkilir (Nav2 BackUp) və eyni missiya yenidən göndərilir — planlaşdırıcı
  yeri yan keçir. Missiya başına 3 cəhd; başqa nasazlıq, geri çəkilərkən ilişmə və ya
  keçməyən nasazlıq missiyanı dayandırır. Nav2 imtina etsə (yol yoxdur), qatlar təmizlənib
  bir dəfə də cəhd edilir.
- **Xəritə dəyişiklikləri** (`rover_perception/map_changes.py`, `map_updater`): xəritədə
  olmayan nöqtələr xana-xana izlənir: 15 s fasiləsiz dəyən, heç vaxt "içindən görünməyən"
  xana statikdir → `/map_updates` (hər iki xəritə qatında `learned_layer`), xəritənin
  yanında `<xəritə>.changes.json`. Hərəkət edən obyektin xanaları tezliklə boş görünür
  (dinamik, yazılmır); kameranın tanıdığı insanlar heç vaxt yazılmır. Lidar sonra o yeri
  3 s boş görsə, silinir. İlişmə yerləri 1 saat qalır. Panel: bənövşəyi (statik), qırmızı
  (ilişmə), "Xəritə dəyişiklikləri" kartında silmə düymələri.
- **Ən yaxın maneə** (`obstacle_monitor`): lidar + kamera, robotun konturundan məsafə
  (`/perception/nearest_obstacle`, panel). Eyni səthə kamera və lidar məsafələri davamlı
  müqayisə olunur; 4 sm-dən çox fərq paneldə xəbərdarlıqdır (kameranın yeri yoxlanmalı).
- **motor_bridge**: nasazlıqda sürətin işarəsi də robot çərçivəsinə çevrilir (irəli gedəndə
  "−0.58 m/s" yazılırdı). **Jurnal**: `kind` adlı sahə artıq yazını sındırmır.
- **Firmware v6.4** (qurulub, yazılmayıb): itələmə təkər tərpənən an sıfırlanır, sürət
  qoruyucusu işə düşəndə öyrənilmiş yük azalır. Model: yüklü 0.1 m/s başlanğıcda
  0.28 → 0.21 m/s, dayan-başla ikinci başlanğıc 0.80 → 0.54 s.

## Tərpənmə gücü ölçməsi (2026-12-10)

`breakaway/` (C++, ROS-suz): `make -C breakaway && make -C breakaway test`, sonra servis
dayandırılmış halda `breakaway/breakaway --dry` (yalnız oxuyur), `breakaway/breakaway`.

İlk ölçmə (kompüter və avadanlıq robotun sol tərəfinə qoyulandan sonra): **robotun sağ təkəri**
tək 362–373, iki təkər birlikdə 365–370 PWM-də tərpənir (2026-10-15: 330–410). **Robotun sol
təkəri** (sürücünün sağ kanalı) heç bir sınaqda, 900 PWM-də də, nə irəli, nə geri tərpənmədi:
enkoder 0 impuls, giroskop 0°. Həmin gün səhər robot 0.31 m getmiş, sonra bu təkər 850-də
STALL vermişdi. Yük deyil, nasazlıqdır (enerji/kontakt ya da mexaniki blok); təmirdən sonra ölçmə
təkrarlanmalıdır.
