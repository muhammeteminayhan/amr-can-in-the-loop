# Mülakat notları

Her milestone sonunda: verilen tasarım kararları, alternatifleri, neden bunu seçtiğimiz ve
3 olası mülakat sorusu + kısa cevap.

## M0 — Ortam

**Kararlar**
- Her ROS komutu temiz bir ortamda (`env -i`, sadece `/opt/ros/humble`) çalışıyor. Sebep:
  `~/.bashrc` başka bir projenin overlay'ini ve `ROS_DOMAIN_ID=13`'ü yüklüyor; paket
  gölgelenmesi ("neden eski node çalışıyor?") en pahalı hata türlerinden. Bu projede
  `ROS_DOMAIN_ID=42`, `ROS_LOCALHOST_ONLY=1`.
- Uyarılar hata (`-Werror`), clang-format + clang-tidy + ruff CI'da zorunlu. Gömülü tarafa
  taşınacak kodda `-Wconversion` da açık: `int16` ↔ `float` dönüşümleri sessiz kalmamalı.
- CI iki iş: ROS konteynerinde build/test/lint; çıplak `ubuntu-22.04` runner'da vcan testleri
  (konteynerde kernel modülü yüklenemez).
- Alternatif: Docker ile geliştirme. Host'ta Docker istenmedi; CI zaten konteyner kullanıyor.

**Sorular**
1. *Neden `colcon` komutlarını doğrudan değil de Makefile/ws_exec üzerinden çalıştırıyorsun?*
   — Tekrarlanabilirlik: kabuktaki overlay ve ortam değişkenleri sonucu değiştirmesin. CI ile
   aynı ortam, aynı komut.
2. *CI'da vcan nasıl test edilir?* — Konteynerde modül yüklenemez; GitHub'ın VM runner'ında
   `linux-modules-extra` + `modprobe vcan` yapılır. Olmazsa testler "skip" olur ve bu açıkça
   raporlanır, sessizce "pass" sayılmaz (`AMR_REQUIRE_VCAN=1` skip'i hataya çevirir).
3. *Üretilen kodu (cantools) neden repoya koydun?* — Build cantools'a bağımlı olmasın, ESP32
   tarafı da aynı dosyayı kullanabilsin. Kayma riskine karşı CI yeniden üretip `git diff
   --exit-code` ile karşılaştırıyor.

## M2 — Protokol + ECU çekirdeği

**Kararlar**
- **DBC tek doğruluk kaynağı.** C kodu cantools ile üretiliyor; C++ tarafındaki enum'lar
  `static_assert` ile üretilen sabitlere bağlı. DBC değişirse derleme kırılır.
- **CAN ID önceliği güvenlik önceliğini izler:** ESTOP 0x010 < ECU_FAULT < MODE_REQ < WHEEL_CMD
  < WHEEL_FB < STATUS < heartbeat'ler. Yoğun yükte en son gecikecek mesaj e-stop olur.
- **E2E koruma (AUTOSAR E2E Profile 1 benzeri):** CRC-8 SAE J1850 + 4 bitlik sayaç; CRC'ye
  2 baytlık Data ID (CAN ID) katılıyor. Böylece yanlış ID'ye düşmüş ama CRC'si tutan bir çerçeve
  de reddediliyor. CAN'in kendi CRC-15'i hat hatasını yakalar ama yazılım hatasını (eski veri,
  takılmış sayaç, yanlış adres) yakalamaz.
- **Hata oranı için leaky bucket:** tek bir bozuk çerçeve arıza değil; +8/−1 ile sürekli
  %11'in üzerindeki hata oranı FAULT'a götürür. Yanlış tetikleme hesabı docs/protocol.md'de.
- **ECU durum makinesi:** BOOT → READY → ENABLED; FAULT ve ESTOP mandallı, reset sadece
  dururken ve ENABLED'a doğrudan dönmez (önce READY). Durdurma kategori 1 (kontrollü
  yavaşlama, sonra tork kesme), ISO 3691-4 / IEC 60204-1 fikirlerine benzer ama **sertifikalı
  değil**.
- **Çekirdek ROS'suz ve OS'suz, döngüde heap yok, `-fno-exceptions -fno-rtti`.** HAL arkasında
  saat, motor sürücü, enkoder, CAN. ESP32'ye taşımak = HAL'ı yeniden yazmak.
- **Anti-windup:** clamping (koşullu entegrasyon). Test, saf PI ile karşılaştırıyor: aşma
  < 1.4×, oturma ≥ 4× hızlı.
- **16 bit sarmalama:** enkoder ve zaman damgası `int16_t(uint16_t(a - b))` ile; ±32767
  sayım / ±3.2 s'lik pencere dokümante edildi.
- Alternatifler: CANopen (CiA 402) — gerçek sürücülerde standart, ama bu projenin amacı
  protokol tasarımını göstermek; README'de "gerçek üründe CANopen/J1939 düşünülür" notu var.

**Sorular**
1. *CAN zaten CRC kullanıyor, neden ayrıca CRC-8?* — CAN CRC'si fiziksel katmanı korur.
   Gateway/bridge yazılım hatası, eski verinin tekrar gönderilmesi, yanlış ID'ye yazılan
   payload gibi uçtan uca hataları yakalamaz. E2E sayaç + Data ID'li CRC bunlar için.
2. *Komut zaman aşımı neden 100 ms, heartbeat 250 ms?* — Komutlar 100 Hz'de (10 ms) geliyor;
   100 ms = arka arkaya 10 kayıp çerçeve. Bağımsız %1 kayıpta bu saatte ~4·10⁻¹⁵ yanlış
   tetikleme demek (hesap docs/protocol.md'de; ölçüm M5'te).
   1 m/s'de 100 ms tepki ≈ 10 cm ek durma mesafesi; bu bütçe M5'te ölçülecek.
3. *Mandallı arıza neden otomatik temizlenmiyor?* — Otomatik toparlanma, kesik kesik bağlantıda
   robotun kendi kendine tekrar hareket etmesi demek. Reset bilinçli bir operatör eylemi
   olmalı ve sadece duran sistemde kabul edilmeli.

**Kayıtlı CAN oturumu (fixture, 2026-12-30)**
- `amr_bench.can_fixture`, vcan0 üzerinde gerçek host yığını, ECU sim ve e-stop düğümüyle
  betikli bir oturum kaydediyor: açılış, enable, 0.5 m/s sürüş, e-stop, kontrollü duruş,
  bırakma, tekrar enable, disable. Log 10.5 s, 2060 çerçeve, metadata'sı yanında.
- Test yalnızca "çözülüyor mu" diye bakmıyor, protokolün özelliklerini de kontrol ediyor:
  sayaçlar, durum sırası, her geçişin nedeni (son MODE_REQ / ESTOP_CMD), ECU_FAULT'un
  hemen gelmesi (0.6 ms), komut sayacı yankısı, hız takibi (%2) ve e-stop sonrası duruş.
  Fixture'dan tek bir çerçeve ya da bırakma çerçevesi silinince ilgili test kırılıyor.
- Kayıt iki şey gösterdi, birim testleri göstermemişti. (1) Donanım tekrar
  configure edilince host sayaçları 0'dan başlıyor. ECU eski referansı tuttuğu için bunu
  sıra hatası sayıyor (0 → 3) ve ilk ENABLE'ı reddediyor; tekrar deneme 53 ms sonra
  geçiyor. (2) HB_HOST 50 ms değil, 50 veya 60 ms'de bir gidiyor: "50 ms geçti mi"
  kontrolü 10 ms'lik write() döngüsünde yapılıyor ve `last = now` ile kayıyor.
- **Düzeltmeler (1846182).** (1) Hangi taraf? Host'un sayaçları korumasını sağlamak da
  mümkündü, ama bu yalnızca yeniden configure'ı çözerdi; host süreci yeniden başlarsa
  sorun yine çıkardı. Alıcı tarafı daha sağlam: host heartbeat zaman aşımından (250 ms)
  uzun süre geçerli bir şey göndermediyse ECU, HB_HOST, WHEEL_CMD ve MODE_REQ'in
  referansını sıfırlıyor. Güvenlik gerekçesi: bu sessizlikten sonra ECU zaten ENABLED
  değil (komut zaman aşımı), ENABLE için de 250 ms içinde kabul edilmiş bir heartbeat
  gerekiyor. Yani tek bir eski ya da tekrar oynatılmış çerçeve tekerleği döndüremez.
  ESTOP_CMD ayrı bir düğümden geliyor, kendi referansını koruyor. (2) `TxSchedule`:
  zamanlar sabit bir ızgarada (önceki zaman + periyot), en fazla periyodun onda biri
  kadar erken gönderim serbest. Aralık 50 ms ± döngü jitter'ı, ortalama tam 50 ms.
  Aynı hata e-stop tekrarında da vardı, ikisi de aynı sınıfı kullanıyor.
- Yeniden kayıt: 0 sıra hatası, tek ENABLE yetiyor, 134 heartbeat aralığının 130'u
  50 ± 1 ms. Yeni üç fixture testi eski kayıtta kırılıyor, yenisinde geçiyor.
- Yan etki: FMEA E4'te (%5 kayıpta e-stop) en kötü kilitlenme süresi 60 ms'den 52 ms'ye
  indi. Eski 60 ms de aynı yuvarlamadan geliyordu: ilk çerçeve kaybolunca tekrar 60 ms
  sonra gidiyordu. Bir zamanlama hatası, raporlanmış bir güvenlik sayısında da saklı
  olabiliyor.

**Sorular**
4. *Fixture neden bir birim testinden daha değerli?* — Birim testi iki tarafı tek tek
   kendi varsayımlarıyla sınar. Kayıt, iki gerçek uygulamanın birbirini nasıl gördüğünü
   gösterir. Sayaç sıfırlanması da ancak tam bir yaşam döngüsünde (e-stop → tekrar
   configure) ortaya çıktı.

## M3 — ros2_control donanım arayüzü

**Kararlar**
- **Protokol mantığı ROS'tan ayrı (`DriveClient`).** Plugin ince bir kabuk; enkoder açma,
  hız tahmini, bağlantı denetimi, RTT ölçümü ROS'suz test ediliyor.
- **Deterministik entegrasyon testi:** gerçek ECU çekirdeği + motor modeli, simüle saat ve
  bellek içi CAN otobüsü (`MemoryBus`) ile. vcan ve ROS çalışma zamanı gerekmiyor;
  "kablo koptu", "ECU dondu", "kontrol döngüsü takıldı" senaryoları milisaniye hassasiyetle.
- **Humble davranışı kaynaktan doğrulandı:** `read()` ERROR dönerse resource manager
  bileşeni `on_error`'a götürür; SUCCESS dönerse UNCONFIGURED olur ve `write()` artık
  çağrılmaz. Robotu durduran şey ECU'nun kendi komut zaman aşımı — host'a güvenmiyoruz.
- **Aktivasyon = arıza resetinin bilinçli yolu,** ama e-stop'u asla bırakmaz (e-stop ayrı
  düğüm ve ayrı soket üzerinden).
- **Testlerin bulduğu iki gerçek hata:** (1) aktivasyon önbellekteki eski ECU durumuna
  bakıyordu (e-stop bırakıldıktan sonra hâlâ ESTOP görüyordu) → aktivasyon artık bu çağrı
  sırasında gelmiş taze bir durum raporu bekliyor. (2) ECU tekerlekler dururken gelen
  ENABLE/FAULT_RESET isteğini sessizce düşürüyor → plugin istekleri 50 ms'de bir tekrarlıyor.
- **D6 revizyonu:** Humble 2.54 `ros2_control_node` RT olmayan çekirdekte de SCHED_FIFO
  deniyor; kendi kontrol düğümümüzü yazmak yerine stok düğüm + döngüyü ölçen bir controller.
  İlk varsayım yanlıştı; kaynak koda bakınca düzeltildi.
- Alternatif: `read()`'de hata yerine sıfır hız raporlamak. Reddedildi: üst katman (Nav2)
  robotun durduğunu sanır ama sebebini bilmez; açık hata + diagnostics daha dürüst.

**Sorular**
1. *`read()`/`write()` içinde neden tahsis ve blocking yok?* — Bunlar kontrol döngüsünde,
   gerçek zamanlı iş parçacığında çalışıyor. `malloc` ve sistem çağrısında bekleme sınırsız
   gecikme demek. Soket `SOCK_NONBLOCK`, kuyruklar sabit boyutlu, bekleme sadece lifecycle
   geçişlerinde ve sınırlı süreli.
2. *Bağlantı koptuğunda robotu ne durdurur?* — Üç katman: ECU komut zaman aşımı (100 ms, en
   güvenilir çünkü ECU üzerinde), host tarafında `read()` ERROR → controller devre dışı, ve
   diff_drive_controller'ın `cmd_vel_timeout`'u. Gerçek robotta buna ek olarak donanımsal STO.
3. *Tekerlek hızını neden host saatine göre değil ECU zaman damgasına göre hesaplıyorsun?* —
   Host'ta çerçeve alım zamanı soket kuyruğu ve zamanlayıcı yüzünden titrer; ECU örnekleme
   zamanı (100 µs çözünürlük) gerçek ölçüm anı. Böylece host jitter'ı hız tahminine girmiyor.

**M3 tamamlanırken (vcan ile ilk koşu)**
- vcan üzerindeki uçtan uca test iki hata buldu: can modunda `ecu_status_broadcaster` hiç
  başlatılmıyordu (launch'taki `OnProcessExit` eylem listesinin kopyasını alıyor, spawner
  listeye sonradan eklenmişti) ve mock testi controller'ın kendi `update_rate` değerini
  cm'ninki sanıyordu. Ders: bellek içi testler protokolü, gerçek soket testleri ise
  entegrasyonu (launch, parametreler) yakalıyor; ikisi de gerekli.

## M1 — Robot + Gazebo modu

**Kararlar**
- **Fortress'e özgü her şey `amr_gazebo`'da.** `amr_description` simülatörden bağımsız;
  aynı makrolar mock, gz ve can modlarında kullanılıyor. Jazzy/Harmonic'e geçişte sadece bu
  paket değişir.
- **gz modu "ideal sürüş" referansı:** gz_ros2_control doğrudan eklem hızını uyguluyor. M6'da
  CAN zinciri bununla karşılaştırılacak (gz / can / can + %5 kayıp).
- **Headless test:** `-s --headless-rendering` ile sunucu tek başına; GPU LiDAR için EGL
  yeterli. Test koridor duvarlarını LiDAR'da ~1.1 m'de görüyor ve 0.5 m/s komutla odometrinin
  ilerlediğini doğruluyor.
- **Dünya özgün:** 2.2 m koridor, iki oda, yan koridor, koridoru daraltan dolap (Nav2 için
  zorlayıcı nokta).
- Kaynaktan doğrulanan tuzak: Humble spawner'da `-t` zaman aşımı değil `--controller-type`.
  "60" tipinde controller yüklemeye çalışınca Gazebo içindeki cm istisna fırlatıp çöktü.

**Sorular**
1. *base_footprint ile base_link farkı?* — REP 120: base_footprint zemindeki izdüşüm (2D
   navigasyon bu çerçeveyi kullanır), base_link gövdeye bağlı (burada teker aks yüksekliği).
2. *Sim zamanı ile ECU'nun duvar saati nasıl uyuşuyor?* — ECU simülatörü gerçek donanım gibi
   duvar saatinde koşuyor; Gazebo sim zamanında. RTF ≈ 1 şart; M6'da RTF ölçülüp raporlanıyor
   (D4).
3. *Sürtünmesiz sabit küre caster neden?* — Döner caster modellemek fizik adımını
   zorlaştırıyor; ölçmek istediğimiz şey sürüş zinciri. Sınırlama README'de belirtilecek.

## M5 — Güvenlik + hata enjeksiyonu

**Kararlar**
- **Her FMEA satırına bir otomatik test** (`amr_fmea_tests`): host istemcisi, e-stop gönderici,
  veri yolu zamanlama modelli hata enjektörü ve gerçek ECU çekirdeği simüle saatte. Sonuçlar
  deterministik (tohumlu) ve milisaniye hassasiyetinde; donanım ölçümü değil, bunu her yerde
  açıkça yazıyorum.
- **E-stop CAN'de ayrı soket + en yüksek öncelik (0x010), 50 ms'de bir tekrar.** Mandallı;
  bırakma sadece duran tekerde, bıraktıktan sonra READY'e döner, kendiliğinden ENABLED olmaz.
- **Fail-safe kabul:** CRC'si doğru ama sayacı sıra dışı bir e-stop isteği yine de kabul
  ediliyor (yanlış durma güvenli, kaçan durma değil). Bırakma isteği tam E2E kontrolü
  istiyor. Bunu testler buldu: gönderici yeniden başlayınca ilk e-stop 50 ms gecikiyordu.
- **Bilinen sınırlama (E5):** 0x010'dan yüksek öncelikli bir "babbling" düğüm e-stop'u da
  engeller. Robot yine komut zaman aşımıyla duruyor (523 ms), ama bu yüzden gerçek robotta
  e-stop kablolu devre + STO olmalı. Bu katman ISO 3691-4 fikirlerini yazılımda modelliyor,
  sertifikalı değil.
- **safety_supervisor:** diff_drive_controller'dan önceki son kapı: girdi yok / 200 ms'den eski
  / NaN / e-stop → sıfır; hız zarfına kırpma.

**Sorular**
1. *1 m/s'de durma mesafesi ne?* — Simülasyonda 228 mm (kilitleme 1 ms, durma 453 ms; 30 rad/s²
   yavaşlama, kategori 1). Gerçekte kayma ve yük ile daha uzun; sayı modelin sınırıyla birlikte
   söylenmeli.
2. *E-stop'u neden ROS topic'i değil de CAN üzerinden ayrı soketle gönderiyorsun?* — Kontrol
   yolundan bağımsızlık (çeşitlilik): cm takılsa ya da host hâlâ komut bassa bile (E3) ECU
   durduruyor. Ama aynı veri yolunu paylaştığı için tam bağımsız değil → kablolu STO.
3. *CRC-8 neden yetmeyebilir?* — Rastgele çok bitli hataların ~1/256'sını kaçırır (CAN'in
   CRC-15'ini de geçenler arasında). Sayaç + zaman aşımı + hata oranı izleyici birlikte
   kullanılıyor; artık risk FMEA'da yazılı.

## M4 — Zamanlama

**Kararlar**
- Stok Humble `ros2_control_node` (2.54.4) sabit ızgarada uyuyor (`next += period;
  sleep_until`). `loop_probe` her update'te CLOCK_MONOTONIC damgası alıyor: periyot,
  |jitter| ve ızgaraya göre gecikme (alt sınır) hesaplanıyor; yüzdelikler nearest-rank.
- Ölçüm koşucusu FIFO'nun gerçekten verilip verilmediğini /proc'tan okuyor; istenip
  verilmemişse hücre "failed", önkoşulu eksikse "not run (sebep)" — sessizce yanlış sayı yok.
- İlk koşu gerçek bir hata buldu: `update_rate` launch argümanı cm'ye hiç ulaşmıyordu
  (rclcpp `/**` parametrelerini düğüme özel YAML'dan önce uyguluyor). 250/500 Hz hücreleri
  aslında 100 Hz koşmuştu; koşucu artık medyan periyot hedeften %10 saparsa hücreyi
  başarısız sayıyor.
- Komut gecikmesi probu ilk denemede faz kilitlenmesi yaptı: 0.5 s'lik sabit adım periyodu
  10 ms'lik döngünün tam katı olduğu için her adım döngüye göre aynı fazda düştü ve hep
  ~1 ms ölçüldü. Adımlar artık 0.5 s + U(0, 50 ms) aralıkla (seed'li) geliyor.
- Veri yolu istatistikleri yalnızca ölçüm penceresini kapsıyor: candump açılışı da
  yakalıyordu (enable sırası 10 ms'de bir sıfır komut gönderiyor) ve bu her hücreye
  11–19 ms'lik sahte WHEEL_CMD "periyodu" ekliyordu. Analiz düzeltilince tablolar yeniden
  ölçmeden, ham dosyalardan baştan hesaplandı (`run_m4 --reanalyze`); metadata hem ölçen
  koşuyu hem yeniden hesaplayan commit'i tutuyor.

**Sonuçlar** (results/m4_loop_mock.md, results/m4_can.md; i7-13650HX, 6.8 generic çekirdek,
PREEMPT_RT değil, governor powersave; hücre başına 60 s; mikro saniye)
- FIFO'nun etkisi uç değerlerde: 100 Hz mock'ta periyot max 12,884 → 10,212; 500 Hz'de
  stress altında 18 overrun → 0. FIFO açık 12 hücrenin hepsinde overrun 0, |jitter| max
  ≤ 559 µs; FIFO kapalıyken |jitter| max 3,570 µs'ye kadar çıkıyor.
- cmd_vel → ilk değişen WHEEL_CMD gecikmesi: medyan yaklaşık yarım periyot + DDS, max
  yaklaşık bir periyot (100 Hz: max ≤ 10.3 ms; 500 Hz: max 2.2 ms, FIFO kapalı + stress'te
  bir kez 4.2 ms).
- Hesaplanan veri yolu yükü (500 kbit/s için, bit doldurma dahil tam çerçeve uzunluğu):
  100 Hz %5.3, 250 Hz %11.8, 500 Hz %22.6. vcan gerçek bir bit hızı ya da arbitrasyon
  uygulamıyor; bu sayı aynı trafiğin gerçek bir 500 kbit/s veri yolunda ne kadar yer
  kaplayacağının hesabı.
- E2E hatası 0, sıra boşluğu 0 (tetiklenen hücrede tetiklenmeden önceki kısım dahil).
- Bir hücre tetiklendi (250 Hz, FIFO kapalı, stress açık): RT önceliksiz ECU simülatörü
  stress-ng altında bir kez 104 ms geç kaldı; host'un 100 ms bağlantı zaman aşımı devreye
  girdi, donanım arayüzü hata durumuna geçti ve göndermeyi kesti. Tasarlandığı gibi bir
  fail-safe, ama güvenlik açısından sahte tetikleme: ECU aslında ölmemişti. Tabloda
  gizlenmedi, not olarak açıklandı.
- Açıklayamadığım bir şey: FIFO açıkken stress-on hücreleri stress-off hücrelerinden daha
  düşük jitter veriyor (mock 100 Hz |jitter| p99 176 → 48.9). Hipotezim powersave governor
  ve derin uyku durumları (yük altında çekirdek uyanık ve yüksek frekansta kalıyor); test
  etmek root gerektiriyor, bu yüzden hipotez olarak bırakıldı.

**cyclictest taban ölçümü** (results/m4_cyclictest.md; aynı CPU'lar 4 ve 6, 1 ms aralık,
60 s; mutlak uyanma gecikmesi)
- FIFO 80: p50 4–7 µs, p99 11–15 µs, max 117–252 µs.
- SCHED_OTHER: p50 52–57 µs (yükten bağımsız), p99 boşta 283–329 µs / stress altında
  56–58 µs, max 3.4 ms / 2.2 ms.
- SCHED_OTHER'ın medyanı neden hep ~55 µs? Çekirdek normal thread'lerin uykusuna varsayılan
  50 µs "timer slack" ekliyor (güç tasarrufu için uyanmaları gruplamak); RT thread'lere
  uygulamıyor. Bu makinede `/proc/self/timerslack_ns` = 50000. Yani FIFO kapalıyken
  controller manager her döngüde bu kadar geç uyanmaya baştan razı.
- Boşta neden daha kötü? CPU 4'ün uyku durumlarından çıkış süreleri C2 127 µs, C3 1,048 µs;
  boştaki kuyruklar tam bu bölgelerde. stress altında çekirdek hiç uyumuyor. M4'teki
  "stress açıkken daha düşük jitter" gözleminin büyük olasılıkla açıklaması bu; kontrollü
  test (C-state kısıtlama) root gerektirdiği için hâlâ "tutarlı" diyorum, "kanıtlandı" değil.
- Döngüyle karşılaştırma: çıplak bir FIFO thread'i p99 ≤ 15 µs'de uyanırken controller
  manager döngüsünün gecikmesi p99 18–255 µs (ve bu bir alt sınır). Döngünün kuyruğunun
  büyük kısmı zamanlayıcıdan değil döngünün kendisinden (uyku çağrısı, executor, iş) geliyor.
- Hata: çalıştırıcı ilk gerçek koşuda tüm hücreleri "failed" saydı. `--quiet` ve histogram
  birlikteyken cyclictest thread özet satırını basmıyor; öncelik kontrolüm o satırı
  okuyordu. Testteki sahte cyclictest de o satırı basıyordu, yani yanlış varsayımı test de
  taşıyordu. Ders: sahte (stand-in) programı gerçek çıktıdan üret, varsayımdan değil.

**Sorular**
1. *PREEMPT_RT olmayan çekirdekte SCHED_FIFO ne kazandırır?* — Normal görevlerin önüne geçer,
   ama kesme işleyicileri ve çekirdek içi kritik bölgeler yine gecikme yaratır; uç değerler
   (max) RT çekirdekteki kadar sınırlı olmaz. Bunu ölçüp tabloda göstermek planın parçası.
2. *Periyot jitter'ı ile uyanma gecikmesi farkı?* — Sabit ızgarada geç kalan bir döngüden
   sonraki döngü erken gelir; periyot iki kez sapar ama ızgaraya göre gecikme bir kez. İkisini
   ayrı raporluyorum.
3. *Ölçüm neden CPU'ya sabitlenmiş?* — P-core / E-core karışık işlemcide çekirdek değişimi ve
   frekans farkı jitter'a karışır; sabitleme ve governor bilgisi metadata'da.
4. *Ölçüm sırasında güvenlik katmanı tetiklendi; bu ölçümü bozmaz mı?* — Döngü istatistikleri
   geçerli kalıyor (döngü çalışmaya devam etti), veri yolu istatistikleri tetiklenme anında
   kesiliyor. Asıl ders şu: ECU tarafı gerçek zamanlı değilse 100 ms'lik zaman aşımı yük
   altında sahte tetiklemeye yol açabiliyor. Gerçek bir ECU'da bu döngü bir RTOS ya da
   mikrodenetleyicide çalışırdı; simülasyonda bunu FIFO ile taklit ediyorum. M5'teki
   "saatte sahte tetikleme" ölçümünü bu yüzden iki durumda raporlayacağım.
5. *Tablolar ölçümden sonra neden yeniden hesaplandı, bu veri oynamak değil mi?* — Ham
   veriye dokunulmadı; analiz kodundaki hata (pencere dışını saymak) düzeltildi, commit'lendi
   ve aynı ham dosyalar yeni kodla işlendi. Metadata ölçen koşunun komutunu, commit'ini ve
   zamanını ayrıca tutuyor. Ham dosyalar büyük olduğu için repoda değil (ölçüm makinesinde
   duruyor); ölçüm komutu metadata'da, yani ölçüm tekrarlanabilir.
6. *cyclictest neden ayrıca ölçüldü?* — Döngü gecikmesinin ne kadarının işletim sisteminden,
   ne kadarının döngünün kendisinden geldiğini ayırmak için. Aynı CPU, öncelik ve yük
   altında yalnızca uyanma gecikmesini ölçüyor. PREEMPT_RT'ye geçmeye değer mi sorusunun
   cevabı da buradan çıkıyor: işletim sistemi payı p99'da zaten ~15 µs, darboğaz döngü.

## M6 — Navigasyon, CAN döngüde

**Kurulum ve kararlar**
- Harita slam_toolbox ile çıkarıldı; duvarlar SDF'teki gerçek konumlarından en fazla
  0.095 m sapıyor. Konum AMCL + robot_localization (EKF: tekerlek odometrisi + IMU).
- Nav2: MPPI denetleyici, Collision Monitor (durma ve yavaşlama poligonları), hız bölgesi
  filtresi (odalarda %50, dolap daralmasında %60). Komut zinciri hepsi düz Twist:
  Nav2 (MPPI → velocity_smoother) → twist_mux → Collision Monitor → safety_supervisor →
  diff_drive_controller →
  (gz: Gazebo eklemleri | can: CanSystem → vcan → hata enjektörü → ECU → motor modeli →
  Gazebo eklemleri).
- Test hedefleri ayar yapmadan önce kilitlendi (`nav_goals_test.yaml` + hash'i `.lock`'ta;
  koşucu hash tutmazsa çalışmıyor). Ayar için ayrı hedef dosyası var; parametreler test
  hedeflerine bakılarak ayarlanmadı.
- Metrikler AMCL'den değil Gazebo'nun gerçek pozundan: yol uzunluğu, süre, engellere en
  küçük mesafe (robotun ayak izi ile SDF'teki kutular arasında, haritadan değil), temas
  (mesafenin 0'a indiği bölüm sayısı). Kurtarma sayısı Nav2'nin geri bildiriminden.
  Başarı = Nav2 "succeeded" + gerçek pozda hedefe ≤ 0.35 m (hedef denetleyicinin 0.25 m
  toleransı + 0.10 m konumlandırma hatası payı) + temas yok. Her koşuda tüm
  düğümlerin use_sim_time değeri, RTF ve /clock'un duvar saatine göre teslimatı kaydediliyor.
- can modunda ECU sim zamanında (`ecu_sim_gz --clock sim`): use_sim_time altında Humble'ın
  ros2_control_node döngüsü /clock ile ilerliyor; duvar saatinde çalışan ECU, RTF < 1
  olduğunda komutları seyrek görüp CMD_TIMEOUT veriyordu. Tek başına koşan ecu_sim (M3–M5
  zamanlama ölçümleri) CLOCK_MONOTONIC'te kaldı.
- Ölçüm koşucusu ölçmeden önce sistemin gerçekten ayağa kalktığını doğruluyor: /clock
  akıyor mu, Nav2 eylem sunucusu var mı, bt_navigator aktif mi, ve (05b32e5'ten sonra
  eklendi) komut zinciri uçtan uca çalışıyor mu: controller_server'ın komutlarının girdiği
  yere (`/cmd_vel_nav`) küçük bir dönüş komutu gönderip sürüş denetleyicisinin girişinde
  görmeyi bekliyor. Görmezse koşu "başlangıç hatası" olarak kaydediliyor ve yeniden
  başlatılıyor; navigasyon sonucu sayılmıyor ama raporda ayrıca sayılıyor.

**Hatalar ve dersler**
- *Fast DDS başlangıç hataları (üç tür).* (1) Nav2 lifecycle manager'ın change_state
  servis cevabı kayboluyor; Humble'da bu çağrının zaman aşımı yok, sistem sonsuza kadar
  bekliyor. (2) gz_ros2_control eklentisi robot_description servis cevabını beklerken
  Gazebo sunucusu hiç başlamıyor, /clock yok. (3) safety_supervisor'ın /cmd_vel_cm
  aboneliği hiçbir yayıncıyla eşleşmedi: düğüm grafikte hiç görünmüyordu (abonelik
  `_NODE_NAME_UNKNOWN_`), yayıncısı çalışıyordu; sürüş denetleyicisi koşu boyunca sıfır
  aldı, Nav2 0.5 m/s komut verirken robot hiç kıpırdamadı. Üçü de CAN zincirinden
  bağımsız (üçüncüsü gz modunda). Bilinen çözüm CycloneDDS'e geçmek; apt (sudo)
  gerektirdiği ve ölçülen yığını değiştirdiği için bu milestone'da yapmadım, raporda
  sınırlama olarak duruyor.
- *Karışık zaman tabanı → sahte HB_TIMEOUT.* can modunda ECU sim zamanında, kontrol
  döngüsü sim zamanında, ama host heartbeat'i duvar saatindeydi. /clock başlangıçta
  0.3–1 s duruyor, sonra patlama halinde geliyor (100 ms duvar saatinde 398 ms sim);
  patlamada heartbeat bir kez gitti, ECU'nun sim saati 251 ms ilerledi → HB_TIMEOUT
  (6b5a972'de 5 can koşusunun 1'inde, robot hiç hareket etmedi). candump + /clock kaydı
  ile ECU_FAULT çerçevesindeki "detail = 251 ms" eşleşti. Çözüm: CanSystem'de
  `time_base: ros` — heartbeat ve bağlantı zaman aşımı ros2_control'ün read()/write()'a
  verdiği zamanla ilerliyor; simülasyonda launch bunu otomatik seçiyor, donanımda
  `steady`. Kanıt: düzeltmeden sonra etkinleştirme sonrası WHEEL_CMD/HB_HOST oranı her
  denemede tam 5.00 (öncesinde 3.89–6.22).
- *Kendi düzeltmemdeki hata.* İlk düzeltmeden sonra 10 denemenin 10'unda sürüş aktif
  kalamadı. Geçici hata ayıklama çıktısı gösterdi: on_activate sırasında kontrol döngüsü
  kaynak yöneticisinin kilidinde bekliyor, sonra read()'i beklemeden önce aldığı zamanla,
  write()'ı taze zamanla çağırıyor. Callback süresi iki kez sayılmış oldu (bir kez
  steady saatte, bir kez döngü zamanı adımı olarak); callback sırasında alınan çerçeveler
  193 ms eski göründü → bağlantı zaman aşımı. Çözüm: callback'ten sonraki ilk döngü
  zamanı adımında rx zamanlayıcıları yeniden başlıyor (sessiz bir ECU en fazla bir zaman
  aşımı sonra yine yakalanıyor). Birim testi tam bu sırayı (bayat read, taze write)
  üretiyor ve düzeltme olmadan kırılıyor. Ders: "kanıtladım" demeden önce düzeltmeyi
  aynı gerçek senaryoda tekrar koştur; birim testleri benim varsaydığım sırayı test
  ediyordu, ros2_control'ün gerçekte yaptığı sırayı değil.
- *drive_enable erken pes ediyordu.* /clock başlamadan controller manager hiçbir servise
  cevap vermiyor; script cevapsızlığı "bilinmeyen durum" sayıp 5 s sonra çıkıyordu (10
  denemenin 3'ünde sürüş hiç etkinleşmedi). Artık süre dolana kadar yeniden deniyor.
- *%5 kayıptaki tek kayıp koşu kayıp yüzünden değildi.* can + %5'in 2. koşusu, sürüş
  etkinleştikten 4.6 s (sim) sonra ECU CMD_TIMEOUT ile 6 bacağın hepsini kaybetti. İlk
  tahminim çerçeve kaybıydı; hata hep kayıplı koşulda görünüyordu. Kontrol: candump'ı
  iki tarafta (vcan0 = host'un gönderdiği, vcan1 = ECU'nun aldığı) ECU'nun WHEEL_FB
  içindeki saatine eşledim: hatadan önce host'un kendisi 102 ms (ECU zamanında) hiç
  WHEEL_CMD göndermemişti, boşluk vcan0'da da var → host duraksaması, kayıp değil.
  Kayıplı ve kayıpsız açılışları aynı oturumda sırayla koşturunca (A/B) %0'da da çıktı.
  /proc'tan iş parçacığı örnekleyicisi (2 ms, root gerektirmiyor): duraksama boyunca
  controller manager'ın /clock ile uyanan bütün iş parçacıkları sustu (1000+ uyanmadan
  ~20'ye), CPU 4 çoğunlukla boştu → CPU açlığı değil; DDS ~0.34 s boyunca bu sürece veri
  teslim etmedi (o sırada bazen /clock kaydedici, bazen ECU da etkilendi; Gazebo yayına
  devam etti). Hepsi aynı anda: Nav2 lifecycle manager sunucuları sırayla aktive
  ederken (yeni bond'lar) iki spawner aynı anda yeni katılımcı olarak geliyordu. Kararlı
  durumda yeni süreçlerle controller manager servislerini çağırmak duraksama üretmedi.
  42 açılışta 5 duraksama, 5'i de CMD_TIMEOUT; ECU doğru davrandı. Kök neden Fast DDS'in
  içinde, bulamadım. Düzeltme: tork en son. Donanım önce sadece yapılandırılıyor (arayüzler
  var, heartbeat gidiyor, ECU READY'de, komut zaman aşımı kurulu değil), tek spawner tüm
  denetleyicileri başlatıyor, sürüş ancak Nav2'nin iki lifecycle manager'ı `is_active`
  dedikten sonra etkinleşiyor. Gerçek robotta da doğru sıra bu. Ders: iki üç olaydan
  "kayıplı koşulda oluyor, demek ki kayıp" çıkarımı yapma; önce kimin sustuğunu ölç
  (host mu, hat mı), sonra koşulu karşılaştırmalı tekrarla.
- *Düzeltmeyi nasıl doğruladım.* Eski sırayla 42 açılışta 5 duraksama vardı. Yeni sırayla
  (621ad2c) aynı araçlarla 30 açılış yaptım, %0 ve %5 kayıp sırayla. Sürüşün etkinleştiği
  28 açılışta hiç duraksama ya da hata yok. Kalan 2 açılışta Nav2 başlangıçta takıldı
  (kaybolan change_state cevabı); sürüş doğru şekilde etkinleşmedi. 5/42'ye karşı 0/28
  için Fisher testi p ≈ 0,08 veriyor, yani istatistik tek başına kanıt değil. Asıl argüman
  mekanizma: ECU READY'deyken komut zaman aşımı kurulu değil, duraksamanın olduğu açılış
  penceresinde sürüş artık etkin değil.
- *CI 10 gün kırmızı kaldı, fark etmedim.* M6'nın ilk commit'inde amr_navigation,
  amr_gazebo'ya bağımlı oldu. CI amr_gazebo'yu zaten dışarıda bırakıyordu; rosdep bağımlılığı
  çözemeyip iki işte de durdu. Yerelde her şey geçtiği için görmedim. Düzeltme: iki
  simülasyon paketini tek bir listede dışarıda bırakmak. Ders: her push'tan sonra CI'ın
  sonucuna bak; yerelde geçen test CI'da geçtiği anlamına gelmiyor.
- *Ölçüm ortasında makine yeniden başladı.* can koşulu 30 bacağın 21'inde kesildi. Kısmi
  veriyi yeni koşularla birleştirmedim; koşulu baştan koşturdum, kesilen veriyi ayrı
  klasörde tuttum. Aynı makinede başka bir oturumun Gazebo'su bir koşuyla çakıştığında da
  o koşunun RTF'ini ve bacak sürelerini diğerleriyle karşılaştırıp not düştüm.

**Sonuçlar**
- Son ölçüm (gz 5eba1c9, can ve can + %5 59ebcf7; aralarındaki tek fark docs/FMEA.md):
  üç koşulda da 30 bacağın 30'u başarılı. Görev süresi medyanı 182,2 / 183,6 / 181,1 s,
  yol 60,6 m, engellere en küçük mesafe 0,14–0,15 m. Temas ve kurtarma davranışı yok.
- Adım yanıtı: CAN zinciri adımın %50'sine varışa 16–40 ms ekliyor (bir veri yolu
  periyodu, ECU'nun PI döngüsü ve motor gecikmesi); kalkışta %11 aşma var. %5 kayıp
  bunun üstüne 2–3 ms ekliyor.
- *Ana sorunun cevabı.* Zincir çalıştığında navigasyon neredeyse hiç değişmedi, çünkü
  Nav2'nin komutları zaten rampa: MPPI 20 Hz'de, velocity_smoother ivmeyi 0,8 m/s² ile
  sınırlıyor. Sürüşün ek gecikmesi bir denetleyici periyodundan (50 ms) kısa. Kayıp
  çerçeve 10 ms sonra yenisiyle değişiyor; bu süre 100 ms'lik zaman aşımının çok
  içinde. Navigasyonu asıl değiştiren entegrasyon hatalarıydı: karışık zaman tabanı,
  çift sayılan callback süresi ve başlangıçtaki DDS duraksaması. Bunları ancak zincirin
  tamamı döngüdeyken görebildim. Düzeltilene kadar koşu kaybettirdiler (6b5a972'de can
  24/30, b53d4f5'te can + %5 24/30).
- *RTF iki açılış arasında farklıydı.* gz'de 1,00, can'da 0,74, can + %5'te 0,80 çıktı. İlk
  bakışta "CAN modu simülasyonu yavaşlatıyor" gibi görünüyordu. Kontrol için yeni
  açılışta bir gz koşusu yaptım: o da 0,70 çıktı, yani sebep sürüş modu değildi. Önce kök
  nedeni bulamadım: ısıl kısma sayaçları sıfırdı, sıcaklık normaldi. Aynı makinede çalışan
  başka bir oturum ipucunu verdi; ben ölçerek doğruladım. Laptop'un firmware'i sürekli
  yükte paket güç limitini düşürüyor. RAPL'ın MMIO arayüzündeki limit 140 W'tan 10 W'a
  iniyor; MSR'deki limit 115 W'ta sabit kalıyor. Limit 10 W'ta kaldığı 40–50 s boyunca
  bütün çekirdekler 400 MHz'de çalışıyor. Saniyede bir örnekleyerek yaptığım gz koşusunda
  RTF tam o pencerelerde 0,25'e düştü, geri kalanında 1,00'dı. Bütün düğümler sim
  zamanında ve ECU /clock ile kilitli olduğu için yavaşlama her şeyi eşit etkiliyor.
  Ayrıca b53d4f5'teki can ölçümü RTF 1,00'da aynı sonucu vermişti. Bu yüzden
  karşılaştırma geçerli. Ders: metadata'da governor yetmiyor, güç limiti ve frekans da
  kayıtta olmalı. clock_probe artık her koşuda ikisini de saniyede bir yazıyor.
