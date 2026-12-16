# Robotun yeni sürücüsü: hoverbord lövhəsi + ESP32

Robotun iki hub mühərrikini hoverbord ana lövhəsi fırladır. ESP32 ona UART ilə sürət əmri verir,
IMU-nu oxuyur və PC ilə köhnə protokolla danışır. BTS7960 sürücüləri və enkoderlər lazım deyil.

**Vəziyyət (2026-12-16): düzəldilmiş lövhə proqramı və ESP32 v7.0 robotdadır və 0.05–0.3 m/s sürətdə yerdə sınanıb.
Robotun ayarında `max_speed` 0.3 m/s-dir; daha yüksək sürət sınanmayıb. Real robotda hələ yoxlanmayıb: RX/TX və ya holl
naqili çıxanda dayanma, maneə qarşısında tam sürətdən dayanma.**

| Qovluq | Nədir |
|---|---|
| `esp32/` | ESP32-S3 proqramı v7.0 (PlatformIO). IMU hissəsi v6.4-dəndir |
| `board/` | hoverbord lövhəsinin proqramı: `hoverboard_lahiye_2026-12-16/hoverboard/esc_f103`-ün düzəldilmiş nüsxəsi (GPLv3) |
| `test_host/` | kompüter sınaqları: `./run.sh` |
| `gazebo/` | eyni sınaqların Gazebo və RViz-də nümayişi: `./demo.sh` |

## Naqillər (3 naqil)

| ESP32-S3 | Hoverbord lövhəsi |
|---|---|
| GPIO18 (RX) | PA2 (TX) |
| GPIO21 (TX) | PA3 (RX) |
| GND | GND |

Həmin konnektorun qırmızı 12–15 V naqili **heç yerə qoşulmur**. Siqnal 3.3 V-dur.

## Lövhə proqramında dəyişən (kodda `v2` ilə işarələnib)

`link_f103.c`:
- ESP32-dən əmr kəsiləndə (150 ms) lövhə özü 3 m/s² ilə əyləc edir. Əvvəl mühərriklər sönürdü və robot yuvarlanırdı.
- Bir təkər xəta verəndə (holl, ilişmə) ikisi də dayanır və ESP32 0 əmri verənə qədər dayanmış qalır.
- 80 °C-də əyləclə dayanır (85 °C-də `motor.c` mühərrikləri söndürür).
- SETUP gəlməyincə sürmür: təkərlərin istiqaməti bilinməlidir.
- Sürət əmri 3 m/s²-dən tez dəyişmir və təkərin faktiki sürətindən başlayır.
- Sol və sağ təkər eyni əmrdə eyni sürətlə gedir (əvvəl 1 dövr/dəq fərq vardı).
- Zədəli kadr növbəti kadrı korlamır.

`motor.c`:
- Sürət tənzimləyicisi: `SPD_KP` 256 → 1280, `SPD_KI` 8 → 4. Köhnə qiymətlər yükdə yellənirdi (real robotda 0.1 m/s əmrində
  0.03–0.2 m/s). Real yazılışa uyğunlaşdırılmış modeldə (`RES=1.5 FS=0.36 FR=0.2`) indi 0.096–0.105 m/s. Robotda
  0.05 m/s-də dayanıb-sıçrama itib.
- Dayananda mövqe saxlama yumşaldılıb (`rover_hold`). Modeldə 30 kq robot hər dayanmadan sonra ±10 mm yellənirdi.
- Sərt əyləcin sonunda robot geri sıçramır: lövhə saxlama rejiminə 35 dövr/dəq-də keçir (əvvəl 15) və yeri təkər
  dayananda yadda saxlayır. Modeldə 1.39 m/s-dən dayananda 30 kq robot 4–5 sm geri qayıdırdı, indi 1 sm.
- Saxlama qüvvəsi məhduddur (`HOLD_CMD_MAX` 140): real robota uyğun modeldə 30 kq robot 5 % yoxuşda tərpənmir, 8 %-də
  sürüşür.
- Fırlanan təkər işə salınanda onun sürətindən başlayır.

## Giroskopla dönmə

ESP32 hər 20 ms-də təkərlərdən istənən dönməni giroskopla müqayisə edir və fərqi təkərlərə ±60 mm/s-ə qədər düzəlişlə
aradan qaldırır (`turn_correction`, `hover_drive.c`). Modeldə sol təkər 3 % böyük olanda 8 saniyəlik düz yolda robot
giroskopsuz 1.9°, giroskopla 0.2° dönür. Dayananda və kalibrləmə rejimində işləmir.

## ESP32-nin dayandırma səbəbləri (`hover_drive.h`)

1 təkər ilişib, 2 əks fırlanır, 3 çox sürətli, 5 idarə dövrü dayanıb, 7 lövhə cavab vermir, 8 holl datçiki,
9 lövhə qızıb, 10 batareya zəif, 11 lövhədə köhnə proqram, 12 dönmə giroskopla uyğun gəlmir.

Xəta yalnız səbəb aradan qalxanda, əmr 0 olanda və təkərlər dayananda silinir.

## Avadanlıq yığılanda yoxlanmalı

`esp32/src/hover_drive.h`:
- `HOVER_CIRC_01MM` – təkərin çevrəsi, 0.1 mm (5184 = 165 mm diametr, ölçülüb)
- `HOVER_SETUP_FLAGS` – hansı təkər tərsinə quraşdırılıb
- `HOVER_TRACK_MM` – təkərlər arası məsafə (522 mm: yerində dönmədən, lidar və giroskopla; təkərlərin xarici məsafəsi 590 mm)
- `HOVER_BATT_LOW_CV` – batareyanın aşağı həddi (21.00 V; 24 V batareya, **növü təsdiqlənməyib**)

`~/.rover/robot.yaml` yalnız avadanlıq dəyişəndə: `wheel_diameter` 0.165, `ticks_per_rev` 5184 (hər iki təkər),
`track` 0.522, `center_x` -0.17 (təkər oxu platformanın ortasından 17 sm arxada), `reversed` false, lidar və kameranın hündürlüyü.

## Qurmaq

```
board/build.sh                 # -> board/build/esc_f103.bin
cd esp32 && pio run            # yalnız kompilyasiya
test_host/run.sh               # bütün sınaqlar, ~15 s
```

## Gazebo və RViz nümayişi

```
gazebo/demo.sh                          # 10 sınaq, dövr edir; bir dövr ~2.5 dəqiqə
gazebo/demo.sh build                    # proqram dəyişəndən sonra: yenidən qurur və açır
gazebo/demo.sh gui:=false rviz:=false repeat:=false    # pəncərəsiz, nəticələr terminalda
```

Simulyasiyadakı robotun təkərlərini `board/` və `esp32/` qovluqlarındakı proqramların özü fırladır; PC tərəfində də
robotun real `motor_bridge` qovşağı işləyir. Əsl robota toxunmur: ROS domeni 72, ayrı Gazebo bölməsi, virtual port.

- **Gazebo** (solda): robotun üstündəki lampa yaşıl = hazırdır, qırmızı = xəta ilə dayanıb, sarı = lövhə hazır deyil.
- **RViz** (sağda): yuxarıda sınağın adı, təkərlərin sürət qrafiki və nəticələr; aşağıda robotun həqiqi yolu (ağ),
  odometriyası (yaşıl), xətanın yeri (qırmızı dirək) və dayanma məsafəsi.
- Pəncərələrdən birini bağlamaq hər şeyi dayandırır.

## Yerdə ilk sınaq (2026-12-16, lövhədə ilkin proqram, 24.1 V)

- `+` əmr robotu irəli aparır; hər iki təkərin istiqaməti düzdür.
- Məsafə: təkərlər 530 mm, lidar 520 mm.
- 0.05 m/s: robot dayanıb sıçrayır (0–0.15 m/s). 0.1 m/s: sürət 0.04–0.19 m/s arasında yellənir. Kompüter modeli bunu
  göstərmir, səbəb lövhənin sürət tənzimləyicisi idi (düzəldilib, aşağıya bax).
- Sol təkər eyni əmrdə sağdan 12–19 % çox gedir (ilkin proqramın yuvarlaqlaşdırması; `board/`-da düzəldilib).
- Lövhənin temperaturu ~15 dəqiqədə 51-dən 58 °C-yə qalxıb (dayananda da mühərriklər təkərləri saxlayır).

Sınaq variantı (ilkin lövhə proqramını ən çox 0.1 m/s ilə sürür, özünü 7.9 kimi tanıdır), ayrıca qovluqda qurulur:
`PLATFORMIO_BUILD_DIR=/tmp/v79 PLATFORMIO_BUILD_FLAGS=-DHOVER_OLD_BOARD_MM_S=100 pio run -t upload --upload-port <ESP32 portu>`

v6.4-ün ehtiyat nüsxəsi: `backup/esp32_v6.4_first2MB_2026-12-16.bin` (0x0 ünvanına yazılır; `backup/` yalnız laptopdadır, GitHub-da yoxdur).

## Düzəldilmiş proqramla yerdə sınaq (2026-12-16, 23.6 V)

Robotun öz əmr zənciri ilə (`/cmd_vel_nav` → velocity_smoother → collision_monitor → mühərriklər), 2 m düz irəli:

| Əmr | Orta sürət (min–maks) | Dayanma yolu | Dayanma vaxtı | Odometriya / lidar | Dönmə (lidar) |
|---|---|---|---|---|---|
| 0.2 m/s | 0.203 (0.171–0.249) | 5.9 sm | 0.52 s | 2.063 / 2.039 m | −0.17° |
| 0.3 m/s | 0.300 (0.272–0.330) | 9.9 sm | 0.62 s | 2.104 / 2.090 m | −0.06° |

- Hər sürətdə bir sürüş. Dayanma yolu "dur" əmrindən sayılır; maneəni görməyə gedən vaxt buraya daxil deyil.
- Rəqəmlər ~0.19 s gecikmə və 1 m/s² əyləclə uyğundur (yol ≈ 0.19·v + v²/2).
- 0.1 m/s ilə A → B → A, 2 m: B-də səhv 1.6 sm, A-ya ~5 sm dəqiqliklə qayıdıb.
- Xəritədə tətbiqdən verilən iki nöqtə: hədəfdən 11 sm / 11° və 18 sm / 13°.
- Lövhə dayananda da ~62 °C-dir; işləməyəndə hoverbordu söndürmək lazımdır.

## Yükləmə sırası (hər addım ayrıca razılıqla)

1. Lövhədəki indiki proqramın ST-Link ilə ehtiyat nüsxəsi.
2. `board/build/esc_f103.bin` lövhəyə, 0x08000000 ünvanına.
3. `systemctl --user stop rover`, sonra v7 ESP32-yə. Köhnə v6.4 `../ROS2_DRIVER` qovluğundadır.
4. Təkərlər havada: istiqamət, sürət, RX/TX naqilini çıxarıb dayanma, holl kabelini çıxarıb dayanma.
5. Yerdə yavaş sürüş, odometriyanın ölçülməsi.

## Sınağın sərhədi

Model 30 kq kütlə, sürtünmə və ətalət üçün təxmini ədədlərlə işləyir. Məntiqi yoxlayır, real dayanma məsafəsini yox
(ölçülmüş rəqəmlər yuxarıdadır). Cərəyanlar və yük altında qızma yalnız avadanlıqda görünür.
