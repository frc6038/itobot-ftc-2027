# ITOBOT 017 | RED rota kuru koşusu

## Operatör

Ön ToF doğrulanmadı. Yol, dönüşlerde köşelerin taradığı alan, kamera çıkıntısı ve fren payı tamamen boş olmalı. Robotun gerçek dış ölçüleri ve saha engelleri yazılımda bilinmiyor. Her noktada dönüş merkezinden en uzak robot parçasına kadar olan yarıçapı kontrol edin. Özellikle P1 başlangıcının Y değeri yalnızca 7,7911 inç. Yerleşim veya boşluk şüpheliyse Y onayı vermeyin.

1. Driver Station'da **ITOBOT: Competition Path Dry Run** seçin. Tüm komutlar Gamepad 1 üzerinden verilir.
2. İlk INIT'te MEASURE seçiliyken düz ve boş zeminde referans işareti koyun. Tuşları bırakın. Y ile onaylayın. START'tan sonra LB, RB ve A serbestken kamera ve duruş kontrolünün bitmesini bekleyin. Ready göründüğünde üçünü birlikte basılı tutun. Birini bırakmak, B veya FTC STOP hareketi keser. Otomatik yeniden başlama yoktur.
3. Yerleşmiş 400 tik denemesi tamamlanınca FTC STOP verin. Aynı referansın ilerlemesini milimetre olarak ölçün. Tekrar INIT yapın. Sağ/sol ile bölümü seçin. Yukarı/aşağı 1 mm, RB ile 10 mm, LB ile 100 mm değiştirir. Yazılım gerçek tik toplamını saklar. Ölçek, ölçülen mm / 1000 / gerçek tik değeridir. Kabul aralığı 100–600 mm ve 360–440 tik. Bunlar giriş korumalarıdır. Yeni MEASURE veya uygulamanın yeniden başlaması ölçümü sıfırlar.
4. X hedefi RED SCORING, RED AUDIENCE, BLUE SCORING, BLUE AUDIENCE sırasıyla değiştirir. Saha geometrisi her zaman RED kalır. P1 ve P6 sonlarında yalnız yön hizalanır. Atış ve menzil yaklaşması kapalıdır. Ayar değişikliği Y onayını sıfırlar.
5. Aşağıdaki pozda yerleştirin. Y, START ve aynı basılı tutma işlemini uygulayın. FULL her başarılı bölümden sonra durur. FTC STOP sonrası yeniden yerleştirin, INIT yapın, FULL seçin ve tekrar onaylayın. INIT sırasında B FULL sırasını başa alır. Mesafe girişini değiştirmek de sırayı sıfırlar.

| Seçim | Başlangıç X, Y (inç), yön (derece) | Bitiş |
|---|---|---|
| P1 | 57.0443, 7.7911, 90 | RED[1] ve ilk görüntü hizalaması |
| P4 | 21.8777, 46.105, 180 | C4 (25.1434, 75.9254) üzerinden RED[4] |
| P5 | 26.8902, 111.1114, 87.1579 | RED[5] |
| P4_P5 | P4 başlangıcı | P4 sonunda duruş ve yön kontrolü, ardından P5 |
| P6 | 56.3911, 123.9039, 23.4429 | RED[6] ve ikinci görüntü hizalaması |
| PARK | 56.6522, 108.7096, −89.0156 | RED[7] (11.8526, 106.7255, −177.4641) |
| FULL | P1 başlangıcı | P1 → P4 → P5 → P6 → PARK, beş ayrı onay |

## Denetim ve sınırlar

- Control Hub testcfg üzerinde RL 0, FL 1, FR 2, RR 3. Sol FORWARD, sağ REVERSE. Dört motor BRAKE ve RUN_WITHOUT_ENCODER. Her okumada DriveSnapshot hub önbelleklerini temizler. Ölçü sırası FL, FR, RL. RR yalnız güç alır. IMU DOWN/RIGHT. Sayaç artışı (FL + 2 FR + RL) / 4. Yön +X'ten saat yönünün tersine artar. AutoDrive pozitif dönüşü saat yönünde karıştırır.
- Route.startFor(4, false) FLOWER çıkışındaki P2 konumunu 180° ile kullanır. P2'nin C2 eğrisi, P3 toplama alanı ve oraya bağlantı çalıştırılmaz. P5→P6 doğrudan mevcut RED çizgisidir. P4→P6 kestirmesi yoktur. PedroBridge inçleri metreye çevirir. Sabit geometriye tek yönlü izdüşüm ve PathTracker yön hatası, Straight'in sınırlı dönüş düzeltmesini besler. Yanal çıkış, bağımsız yön interpolasyonu veya zamanla mesafe tahmini yoktur. Gereken yerde önce durup IMU ile döner. P4_P5 konumu sıfırlamaz.
- En çok 5000 tiklik bölüm, 400 tik ileri bakış, 60 tik yoldan sapma sınırı, 40 tik varış ve pivot kayması sınırı. Düz hareket en çok 0,30 ve 18 s, dönüş en çok 0,90 ve 6/8 s. Mesafe denemesi 4 s. Her çalıştırmada toplam 29 s. Kontrol aralığı 100 ms. Ölçülen hızla mevcut Straight fren modeli kullanılır. Dönüş sonunda ±3°, görüntüde ±2,5° ve yeni kararlı kareler gerekir.
- 5202 / 223 RPM / 751,8 tik nominal. Dış oran ve teker çapı teyitsiz. Tek ölçüm yalnız geçici mesafe ölçeğidir. İz genişliği, kalıcı fiziksel hızlar ve tam metrik Pure Pursuit onayı üretilmez. EncoderPose ve Navigation için Calibration.pathReady kapalıdır. MotionPlanner yalnız arayüzdür. AutoBase, Mission ve ShotLock bu kuru koşuda motor veya mekanizma sahibi olmaz. COMPETITION ve FLOWER veto edilir.
- C920 arka görüşte ham XYZ metreye çevrilir. VisionMount önceki referansa bir kez (0, +0,12, +0,12) m ekler. Ek 180° yoktur. Vision Cross'un isteğe bağlı menzil yaklaşmasında uzak hedef negatif ileri komut gerektirir.
- 19 Aralık kayıtlarında üç sol dönüşte mutlak FL/RL farkı 571, 562 ve 613 tik. Aynı koşuların ilk düz adımında 1, 5 ve 2 tik. Dönüşte hesaplanan ileri toplamlar 175,75, 199 ve 297,25 tik. Gerçek merkez kayması, yük altında kayma, teker sıkışması ve sayım kaybı bu verilerle ayrıştırılamıyor. Sol teker bağlantıları, rulolar, yük dağılımı ve enkoder kabloları kontrol edilmeli. Ölçek çarpanları 1 kaldı.
- 19:38 koşusu üçüncü düz adımda 351,5 tikte yaklaşık 0,23 güçte üç sayım da sabit kalınca durdu. 19:42 koşusunda trim sırasında 0,05200 rad hatayla banda girildi ancak duruşta hata 0,05320 rad oldu. İkisi de görüntü hizalamasından önce sonlandı. Koruma eşikleri korunuyor.
- 19:15 görüntü bölümünün 35 kaydı arasındaki boşluklar en çok 20 ms adımla doğrusal ara değerlenerek oynatıldı. Eski denetleyici Stall or reversed encoder 0 ile durdu. Ortak dönüş denetleyicisi bir kurtarmadan sonra 0,67 tepe komutuyla No IMU turn response verdi. Bu kayıtta yeni komutlara karşı fiziksel yanıt yoktur.

## Kayıt

Her INIT ayrı dosya açar. FTC STOP sonrasında depo kökünde `./scripts/latest-auto.sh` çalıştırın. Dosyalar `/sdcard/FIRST/itobot-auto/` altında kalır. Kaynak revizyonu, kurulum, durum, yön, görüntü, örnek zamanı, talep ve sürücüye başarıyla yazılan güç kaydedilir. Applied elektriksel güç ölçümü değildir. Ham ve düzeltilmiş XYZ metre, görüntü yönleri derece, IMU radyan, xyh metre/metre/radyandır. Tek yazıcı, 128 öğelik kuyruk, dosya başına en çok 4096 normal kayıt ve ayrı kapanış satırı kullanır. Taşan kayıt sayısı dropped alanındadır. İşletim sistemi uygulamayı öldürürse kapanış satırı kaybolabilir. Eski oturumlar silinmez.
