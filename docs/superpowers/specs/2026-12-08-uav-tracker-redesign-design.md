# UAV Tracker — Yeniden Tasarım

Tarih: 2026-12-08

## Amaç ve neden

Proje, kamera görüntüsünde başka bir İHA'yı (drone) tespit edip takip eden ve
Teknofest tarzı "kitlenme" kurallarını uygulayan, hedefi takip etmek için
drone'a hız komutları gönderen bir sistem. Mevcut hali iki ayrı betikten
oluşuyor (`tracker_yeni.py`, `drone_kontrol_yeni.py`) ve bir pickle dosyası
üzerinden haberleşiyor.

Proje sahibinin hedefi: **projeyi kendisi için geliştirmek ve GitHub
portföyünde profesyonel görünmesini sağlamak.** Repoyu açan biri (ör. işveren)
ilk bakışta çalışan, düzenli, test edilmiş ve iyi belgelenmiş bir proje
görmeli; ve onu drone olmadan kendi bilgisayarında çalıştırabilmeli.

## Hedefler

1. **Drone tespiti:** Açık bir drone veri setiyle Colab'da eğitilmiş bir
   Ultralytics YOLO modeli. Eğitim notebook'u ve sonuç metrikleri (mAP,
   PR eğrisi, örnek tahminler) repoda.
2. **Tek Python paketi:** `src/uav_tracker/` altında ayrı modüller:
   `detector`, `tracker`, `lock_on`, `controller`, `vehicle`, `pipeline`,
   `overlay`, `config`, `cli`.
3. **Drone olmadan demo:** `uav-track --source demo.mp4 --vehicle dry-run`
   ile video üzerinde tespit + takip + kitlenme + üretilecek komutlar
   ekranda/çıktı videosunda görülür.
4. **SITL / gerçek araç:** `--vehicle udp:127.0.0.1:14550` gibi bir MAVLink
   bağlantı adresiyle ArduPilot SITL'e (veya gerçek araca) komut gönderilir.
5. **Profesyonel repo:** `pyproject.toml`, ruff (lint+format), pytest,
   GitHub Actions CI, İngilizce kod ve README (GIF, mimari şeması, kurulum,
   kullanım, sonuçlar), LICENSE.

## Hedef dışı (non-goals)

- ROS / ROS 2 entegrasyonu.
- Çoklu hedef takibi (aynı anda birden fazla hedefe kitlenme). Tespit birden
  fazla drone bulabilir ama sistem tek bir hedef seçer.
- Gerçek uçuşta doğrulama; SITL ile komut akışının doğrulanması yeterli.
- Masaüstü GUI uygulaması; OpenCV penceresi + çıktı videosu yeterli.
- Kamera görüntüsü üreten fizik simülasyonu (Gazebo vb.). SITL yalnızca araç
  davranışını simüle eder; görüntü video dosyasından gelir.

## Anti-hedefler (teknik olarak çalışsa bile başarısızlık sayılır)

- Demo'nun drone, SITL veya GPU olmadan çalışmaması.
- Koda gömülü sihirli sayılar (320, 480, 0.05...) ve sabit dosya yolları.
- Repoya büyük ikili dosyaların (model ağırlıkları, veri seti) commitlenmesi.
- README'nin vaat ettiği bir komutun çalışmaması.

## Kısıtlar

- Python ≥ 3.10. Windows, Linux ve macOS'ta çalışmalı; CI en az Ubuntu'da.
- `dronekit` kullanılmayacak (bakımı yok, Python 3.10+ üzerinde bozuk);
  araç bağlantısı **pymavlink** ile.
- CPU'da makul hızda çalışmalı (küçük model: YOLO "n" boyutu); GPU varsa
  kullanılır.
- Eğitim Colab'da (ücretsiz GPU) yapılabilmeli.
- Veri setinin ve modelin lisansı, eğitilmiş ağırlıkların GitHub Release
  olarak paylaşılmasına izin vermeli.
- **Lisans: AGPL-3.0** (proje sahibinin kararı). Ultralytics YOLO ve içindeki
  ByteTrack AGPL-3.0 olduğu için repo da AGPL-3.0 olur.
- Hedef araç yalnızca **multikopter (ArduCopter)**; sabit kanat (ArduPlane)
  kapsam dışı. *(Benim kararım: eski kod da Copter içindi.)*
- Yerel GPU (GeForce 920MX, 2 GB) eğitim için yetersiz; eğitim Colab'da.

## Yaklaşımlar

| Yaklaşım | Artı | Eksi |
|---|---|---|
| **A) Tek Python paketi, değiştirilebilir araç arayüzü** (seçilen) | Kolay demo (dry-run), kolay test, Windows dostu, tek süreç → gecikme yok | Robotik dünyasının "standart" çerçevesi değil |
| B) ROS 2 düğümleri | Sektörde en profesyonel görünen yapı | Ağır kurulum, Windows'ta zor, ziyaretçi deneyemez |
| C) İki süreç + ZeroMQ/UDP mesajlaşma | Mevcut ikili yapıya yakın | Daha çok hareketli parça, demo zorlaşır, A'ya göre kazanç yok |

Proje sahibi A'yı seçti (önerilen yol). Gerekçe: portföy için en önemli şey
ziyaretçinin projeyi kolayca çalıştırıp görebilmesi; A bunu en ucuza sağlıyor.

## Kararlaştırılan tasarım

### Mimari / veri akışı

```
FrameSource ──► Detector ──► Tracker ──► TargetSelector ──► LockOnMonitor
 (video/kamera)  (YOLO)     (ByteTrack)   (tek hedef)        (durum makinesi)
                                                │
                                                ▼
                                           Controller ──► Vehicle
                                     (piksel hatası → hız)  (MAVLink / dry-run)
                                                │
                                                ▼
                                             Overlay ──► ekran / çıktı videosu
```

Tek süreç, kare bazlı döngü (`pipeline.run`). Araç komutları ana döngüden
bağımsız sabit bir hızda (varsayılan 10 Hz) gönderilir; ana döngü yalnızca
"son komut"u günceller. Böylece yavaş bir kare araç komutlarını kesintiye
uğratmaz.

### Modüller

- **`config`** — Tüm ayarlar tek bir YAML dosyasında (`configs/default.yaml`),
  tipli dataclass'lara yüklenir ve doğrulanır. CLI argümanları seçili
  alanları ezebilir.
- **`detector`** — `Detector` arayüzü: `detect(frame) -> list[Detection]`
  (bbox, güven, sınıf). Uygulama: Ultralytics YOLO. Ağırlık yolu config'ten;
  yoksa GitHub Release'ten indirip önbelleğe alan bir yardımcı.
- **`tracker`** — Tespitlere kalıcı ID veren çoklu nesne takipçisi
  (ByteTrack; Ultralytics içindeki uygulama veya `supervision` paketi —
  hangisi daha temizse).
- **Hedef seçimi** — Takip edilen hedefin ID'si korunur; hedef yoksa veya
  kaybolduysa, ekran merkezine en yakın ve yeterince büyük tespit yeni hedef
  olur. **Kitlenme sonrası (proje sahibinin kararı, Teknofest tarzı):**
  kitlenilen hedefin ID'si bekleme süresi boyunca "kitlenildi" listesine
  alınır ve seçimden hariç tutulur; sistem başka bir drone'a geçer. Başka aday
  yoksa bekleme süresi dolunca aynı hedef yeniden seçilebilir. *(Benim
  kararım:)* Başka aday yokken drone kitlenilen hedefi takip etmeye devam
  eder, yalnızca bekleme süresi bitene kadar kitlenme süresi sayılmaz.
- **`lock_on`** — Mevcut koddaki kitlenme kurallarını koruyan, ayarlanabilir
  bir durum makinesi:
  - Durumlar: `SEARCHING → TRACKING → LOCKING → LOCKED`.
  - Hedef bölgesi: genişliğin %25–%75'i, yüksekliğin %5–%90'ı (config).
    Kutunun **tamamı** bölge içinde olmalı (eski kodla aynı). *(Benim kararım.)*
  - Minimum hedef boyutu: kutunun genişliği veya yüksekliği karenin %5'inden
    büyük (config).
  - Hedef bölge içinde ve yeterli boyutta **kesintisiz 10 saniye** kalırsa
    kitlenme gerçekleşir, sayaç artar (config).
  - Koşul bozulursa süre sıfırlanır. Ancak kısa tespit kayıpları (varsayılan
    ≤ 0.5 s, config) süreyi sıfırlamaz; bu sürede hedefin son bilinen kutusu
    kullanılır. *(Benim kararım: YOLO-n tek karelerde hedefi sık kaçırır.)* Süre, kare sayısıyla değil gerçek
    zaman damgalarıyla ölçülür (video dosyalarında video zamanı kullanılır).
  - Kitlenme sonrası aynı hedef için tekrar kitlenme sayılmadan önce bir
    bekleme süresi (config).
- **`controller`** — İleri bakan kamera varsayımıyla orantısal kontrol,
  gövde (body) eksenlerinde:
  - Yatay piksel hatası → yaw hızı.
  - Dikey piksel hatası → dikey hız.
  - Kutu boyutu ile hedef boyut farkı → ileri/geri hız.
  - Ölü bölge (deadband), kazançlar ve maksimum hız sınırları config'te.
  - Hata, karenin gerçek boyutlarına göre normalize edilir (sabit 320/480 yok).
- **`vehicle`** — `Vehicle` arayüzü: `connect`, `send_velocity(vx, vy, vz,
  yaw_rate)`, `hold`, `return_to_launch`, `mode`, `close`.
  - `MavlinkVehicle` (pymavlink): `SET_POSITION_TARGET_LOCAL_NED`,
    `MAV_FRAME_BODY_OFFSET_NED`. Kalkış (`arm_and_takeoff`) isteğe bağlı CLI
    bayrağıyla.
  - `DryRunVehicle`: komutları yalnızca kaydeder ve overlay'de gösterir.
- **Güvenlik kuralları** (`MavlinkVehicle` için):
  - Yalnızca araç GUIDED modundayken komut gönderilir; mod değişirse
    komut göndermeyi bırakır.
  - Hedef belirli bir süreden uzun kaybolursa (config) araç yerinde durur
    (sıfır hız).
  - Program çıkışında (ESC, Ctrl+C, hata) sıfır hız gönderilir; RTL isteğe
    bağlı bayrakla.
- **`overlay`** — HUD: tespit kutuları, seçili hedef, hedef bölgesi, durum,
  kitlenme süresi ilerleme çubuğu, kitlenme sayısı, FPS, gönderilen komut
  vektörü.
- **`cli`** — `uav-track` komutu:
  `--source <dosya|kamera indeksi|rtsp url>`, `--config`, `--vehicle
  <dry-run|mavlink adresi>`, `--weights`, `--save <çıktı.mp4>`,
  `--no-display`, `--takeoff <metre>`.
  Ayrıca loglama (standart `logging`, seviye ayarlanabilir); `print`
  kullanılmaz.

### Model eğitimi

- `notebooks/train_drone_detector.ipynb`: Colab'da çalışır; veri setini
  indirir, YOLO "n" modelini eğitir, değerlendirir, ağırlıkları ve
  metrikleri dışa aktarır.
- Sonuçlar (mAP@0.5, mAP@0.5:0.95, PR eğrisi, örnek tahmin görselleri)
  `docs/` altında ve README'nin "Results" bölümünde.
- Eğitilmiş ağırlıklar GitHub Release'e yüklenir, repoya commitlenmez.
- **Kim, nasıl çalıştırır:** Notebook'u builder yazar; proje sahibi onu
  VS Code'da Colab eklentisiyle (kernel = Colab GPU) çalıştırır. Hücre
  çıktıları notebook'a kaydedilir, builder metrikleri oradan okur. Son hücre
  `best.pt` ve sonuç görsellerini yerel makineye almanın bir yolunu sunar
  (eklentide çalışan yöntem yazılırken doğrulanır). Release yüklemesi `gh`
  ile, proje sahibinin onayıyla yapılır.
- **Sıralama:** Notebook planın ilk işidir; eğitim sürerken paket, testler
  ve CI geliştirilir. Ağırlıklar gelene kadar README'deki sonuçlar ve demo
  GIF'i eklenmez (yer tutucu commitlenmez); ağırlık gerektiren demo
  komutları ağırlıklar yayınlandıktan sonra README'ye girer.

### Repo düzeni

```
uav_object_detection/
├─ src/uav_tracker/        # paket
├─ configs/default.yaml
├─ notebooks/train_drone_detector.ipynb
├─ tests/
├─ docs/                   # mimari şema, sonuç görselleri, demo GIF
├─ assets/                 # küçük demo videosu (lisansı uygunsa)
├─ .github/workflows/ci.yml
├─ pyproject.toml
├─ README.md
└─ LICENSE
```

Eski dosyalar (`tracker_yeni.py`, `drone_kontrol_yeni.py`, `pay1.pkl`,
`models/yolov3-tiny.*`) silinir; git geçmişinde kalırlar.

### Testler ve CI

- Birim testleri: kitlenme durum makinesi (zaman damgalı senaryolar),
  controller matematiği (işaretler, sınırlar, ölü bölge), config yükleme,
  hedef seçimi.
- Uçtan uca test: sahte detector + `DryRunVehicle` ile birkaç sentetik kare
  üzerinde pipeline.
- Testler model ağırlığı, kamera veya ağ gerektirmez.
- CI: ruff + pytest, Ubuntu, Python 3.10 ve 3.12.

### README

İngilizce. Sırası: başlık + kısa açıklama + demo GIF → özellikler →
mimari şeması → hızlı başlangıç (kurulum, ağırlık indirme, demo komutu) →
SITL ile çalıştırma → yapılandırma → model eğitimi ve sonuçlar → proje
yapısı → lisans.

## Builder'a bırakılanlar

- Hangi açık drone veri setinin kullanılacağı (lisans kısıtına uymak şartıyla).
- YOLO sürümü (YOLOv8 / YOLO11) ve eğitim hiperparametreleri.
- ByteTrack için Ultralytics içi uygulama mı `supervision` mı.
- Controller kazançlarının varsayılan değerleri.
- Mimari şemasının aracı (Mermaid önerilir, GitHub'da doğrudan çizilir).
- Demo videosunun kaynağı (lisansı uygun, kısa bir drone videosu).
