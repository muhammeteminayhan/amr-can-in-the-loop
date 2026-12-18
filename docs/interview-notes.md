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

## M3 — ros2_control donanım arayüzü (kısmi)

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
