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
