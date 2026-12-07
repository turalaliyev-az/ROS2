# Avtomatlaşdırılmış anbar: simulyasiya

Döşəməyə bərkidilmiş polad rəf (10 sütun × 10 mərtəbə, hər yuvada bir VDA KLT
400 × 300 qutu), rəfin qarşısındakı dəhlizdə relsdə gedən rəf robotu və
dəhlizin başındakı I/O yuvası. Rover I/O yuvasına girir, rəf robotunun
teleskopik çəngəli qutunu birbaşa rover-in üstündən götürür və ya ora qoyur.

Hamısı C++-dadır. Rəf robotunun məntiqi (`src/rack.cpp`, `axis.cpp`,
`stacker.cpp`) ROS-dan asılı deyil: real maşının kontrolleri də eyni kodu
işlədə bilər. Simulyasiya ilə real sürücü eyni interfeysi verir
(`warehouse_interfaces`).

## İşə salmaq

Real robotdan ayrı ROS domenində:

    export ROS_DOMAIN_ID=60 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    ros2 launch warehouse_sim warehouse_sim.launch.xml        # RViz ilə 3D görüntü

Əmrlər (yer: `io` və ya `sütun,mərtəbə`, 0-dan):

    ros2 run warehouse_sim warehouse_cli status               # rəfin doluluğu
    ros2 run warehouse_sim warehouse_cli transfer 3,4 9,9     # yuvadan yuvaya
    ros2 run warehouse_sim warehouse_cli io load KLT-0500     # rover yuvada, üstündə qutu
    ros2 run warehouse_sim warehouse_cli transfer io 0,0 KLT-0500
    ros2 run warehouse_sim warehouse_cli transfer 0,0 io      # rover-in üstünə
    ros2 run warehouse_sim warehouse_cli io undock
    ros2 run warehouse_sim warehouse_cli reset                # qəzanı təsdiqlə

Matris və axtarış:

    ros2 run warehouse_sim warehouse_cli matrix               # 0/1 doluluq və koordinat matrisi
    ros2 run warehouse_sim warehouse_cli find free io         # I/O-dan ən tez çatılan boş yuva
    ros2 run warehouse_sim warehouse_cli find occupied        # robotun durduğu yerdən ən yaxın dolu
    ros2 run warehouse_sim warehouse_cli find item KLT-0042   # qutu hansı yuvadadır
    ros2 run warehouse_sim warehouse_cli store KLT-2000       # rover gətirir: ən yaxın boş yuvaya
    ros2 run warehouse_sim warehouse_cli retrieve KLT-0042    # rəfdən rover-ə
    ros2 run warehouse_sim warehouse_cli demo 20              # 20 dövr giriş + çıxış (RViz-də izləmək üçün)

## Rəf matrisi və axtarış (`rack_index.cpp`)

- **Koordinat matrisi:** hər yuvanın (x, y, z) koordinatı, indeks
  `mərtəbə × sütun_sayı + sütun`. Yuvadan koordinata və koordinatdan yuvaya
  keçid O(1)-dir (rəf müntəzəm addımlı şəbəkədir, axtarış lazım deyil).
- **Doluluq matrisi:** 0/1. Qutu ID-si → yuva: hash cədvəli, O(1).
- **k-d ağacı** (x–z müstəvisi): hər düyündə alt ağacdakı boş və dolu yuva
  sayı saxlanır; istənən növ olmayan budaq dərhal kəsilir. Məsafə metr deyil,
  rəf robotunun **gediş vaxtıdır**: rels və qaldırma eyni anda işlədiyindən
  vaxt = max(rels vaxtı, qaldırma vaxtı), hər biri trapesiya profili. Bu, |dx|
  və |dz|-də monoton olduğu üçün düyünün sərhəd qutusuna olan vaxt düzgün
  aşağı həddir: "əvvəl ən yaxşı" axtarış dəqiq ən yaxın yuvanı tapır.
- Yuva dəyişəndə yalnız yarpaqdan köküyə sayğaclar yenilənir: O(log n).
- Ölçüm (optimizasiyalı, 100 × 100 = 10 000 yuva): ağac 2.2 µs/sorğu (21
  düyün), bütün yuvaları yoxlamaq 25 µs/sorğu. Testdə ağacın cavabı minlərlə
  təsadüfi sorğuda tam yoxlama ilə eynidir.

## İnterfeys

| Ad | Növ | Nə edir |
|---|---|---|
| `/warehouse/stacker/transfer` | action `TransferBox` | qutunu A-dan B-yə: götür, apar, qoy |
| `/warehouse/stacker/state` | `StackerState` | ox vəziyyətləri, rejim, qəza |
| `/warehouse/rack/state` | `RackState` (latched) | hər yuvada nə var |
| `/warehouse/io/state` | `IoState` (latched) | rover yuvadadır, üstündə qutu, çəngəl yuvadadır |
| `/warehouse/io/set` | `SetIo` | rover tərəfi: yuvaya girdi/çıxdı, üstündə nə var |
| `/warehouse/stacker/reset` | `std_srvs/Trigger` | qəzanın operator təsdiqi |
| `/warehouse/rack/find` | `FindCell` | ən yaxın boş/dolu yuva (k-d ağacı) və ya qutunun yeri |

## Təhlükəsizlik qaydaları (kodda)

- Çəngəl uzanıqkən robot relsdə getmir, qalxmır.
- Çəngəl I/O yuvasındadırsa, rover-in vəziyyətinin dəyişməsi rədd edilir
  (`SetIo`); yenə də dəyişsə (real dünyada), rəf robotu dərhal əyləc edir və
  qəza vəziyyətinə keçir: yeni tapşırıq yalnız operator təsdiqindən sonra.
- Hər addımda real vəziyyət yoxlanır: mənbə yolda boşalıbsa, hədəf dolubsa,
  gözlənilən qutu deyilsə, tapşırıq səbəbi ilə dayanır.
- Ləğv edilən tapşırıqdan çəngəldə qalan qutu növbəti tapşırığın hədəfinə gedir.

## Testlər

`colcon test --packages-select warehouse_sim`: oxların hərəkət profili,
rəf, rəf robotunun bütün əməliyyat və xəta halları, rəf matrisi və k-d ağacı
(25 test).

## Növbəti mərhələlər

2. Anbar idarəetməsi (C++): inventar (SQLite), yuva seçimi, giriş/çıxış
   sifarişləri, veb panel (Boost.Beast).
3. Rover inteqrasiyası: anbar xəritəsi, I/O yuvasına dəqiq giriş, təhvil.
4. Tam ssenari testləri və göstəricilər.
5. Real avadanlıq sənədi.
