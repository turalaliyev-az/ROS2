# Anbar idarəetməsi

Sifarişlər, inventar və iki maşının birgə işi: döşəmə robotu (rover) və rəf
robotu. Hamısı C++-dadır; panelin brauzer hissəsi HTML/JS, serveri C++
(Boost.Beast).

## Bütün simulyasiyanı işə salmaq

    export ROS_DOMAIN_ID=60 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    ros2 launch warehouse_manager warehouse.launch.xml            # RViz ilə
    ros2 launch warehouse_manager warehouse.launch.xml auto:=true # sifarişləri sistem özü yaradır

Panel: http://localhost:8100 (eyni şəbəkədən başqa cihazdan da açılır).

- **Qutu qəbul et**: yeni qutu (ad boş qalsa sistem `KLT-####` verir).
- **Qutunu çıxar**: qutunun adı ilə, və ya rəf şəklində dolu yuvaya klik.
- **Avtomatik rejim**: rəfi 50–85 % dolu saxlayan fasiləsiz giriş/çıxış.
- Növbədəki sifariş ləğv edilə bilər; icra olunan sifariş yox.

Sifariş ROS-dan da verilir:

    ros2 service call /warehouse/order warehouse_interfaces/srv/SubmitOrder "{type: 0, item_id: ''}"           # giriş
    ros2 service call /warehouse/order warehouse_interfaces/srv/SubmitOrder "{type: 1, item_id: 'KLT-0042'}"   # çıxış

## Sifarişin axını (`order_engine.cpp`)

| Giriş | Çıxış |
|---|---|
| rover qəbul nöqtəsinə | qutunun yuvası (hash, O(1)) |
| qutu rover-ə qoyulur | rover I/O yuvasına (üstü boş) |
| rover I/O yuvasına | rəf robotu: yuva → rover-in üstü |
| I/O-dan ən tez çatılan boş yuva (k-d ağacı), bu qutuya **rezerv** | rover göndəriş nöqtəsinə |
| rəf robotu: rover-in üstü → yuva | qutu rover-dən götürülür |

İş qalmayanda rover park yerinə gedir. Rezerv edilmiş yuvanı başqa sifariş
almır, qutu orada görünənə qədər. Hər addımın xətası sifarişi səbəbi ilə
dayandırır və paneldə, jurnalda görünür.

## İnventar (`inventory.cpp`, SQLite)

`~/.warehouse/warehouse_sim.db` (simulyasiya): qutular (harada, hansı
vəziyyətdə: stored, outbound, dispatched, missing), sifarişlər (tarixçə,
yenidən başlayanda yarımçıq qalanlar "kəsildi" kimi bağlanır), hadisələr.
Rəfin özü həqiqətdir: heç nə hərəkət etməyəndə qeydlər rəflə tutuşdurulur.

## Real avadanlığa keçid

- Rəf robotu: real maşının sürücüsü eyni `TransferBox` action-ı verəcək.
- Rover: 3-cü mərhələdə rover-in öz naviqasiyası `AmrGo` action-ını verəcək
  (indi `amr_sim`). Qəbul və göndərişdə qutunu indi simulyasiya qoyur/götürür
  (`SetDeck`); realda operator paneldə təsdiq edəcək.

## Testlər

`colcon test --packages-select warehouse_manager`: sifariş axını saxta
maşınlarla (giriş, çıxış, rezerv, rədd halları, xəta, ləğv), SQLite
(yenidən başlanğıc, rəflə tutuşdurma), veb server (HTTP, WebSocket,
təhlükəsiz yol).
