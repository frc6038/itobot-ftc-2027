# ITOBOT: SAFE AUTO

Kırmızı taraf için tek atış noktası. Başlangıç (58.924, 7.7911, 90°), P1 (58.7151, 29.1077, 90.5613°), Point2 (32.6338, 41.4057, 154.755°), PARK (10.9649, 97.3269, 111.1808°). Konumlar inç. Üç düz hattın toplamı 2.797190 m. P1’de şasi −89.4387° yönüne döner. Kamera düzeltmesi eski optik merkeze bir kez uygulanır. Hizalama bu optik çerçevede yapılır.

[FIRST PARK ölçütü](https://ftc-resources.firstinspires.org/ftc/event/official-scorer-training#page=14) robotun en az bir bölümünün LOADING ZONE içinde olmasını ister. Son şasi yönü için ek dönüş yapılmaz. Nominal P1 çıkışından itibaren iki dönüşün mutlak toplamları aşağıdadır.

| Point2 | PARK | Toplam |
|---|---|---:|
| İleri | İleri | 159,3805° |
| Geri | İleri | 200,6195° |
| İleri | Geri | 252,2321° |
| Geri | Geri | 107,7679° |

Her hat için durulmuş IMU yönünden daha az dönüş gerektiren sürüş yönü seçilir. Nominal durumda şasi −25,245° ve −68,8192° yönlerindeyken iki hat da geri gidilir. Ön mesafe sensörleri arka tarafı göremez. Geri gidilecek alan boş olmalıdır.

Konum tahmini geçişlerde korunur. Dönüş sırasında ön enkoderlerin ortak hareketi IMU ile saha eksenlerine yansıtılır. Yanal kayma ölçülemez. `scrubSpreadM` ön tekerlerden ve üç enkoderden çıkarılan boyuna yolların biriken mutlak farkıdır. Gerçek konum hatası bilinmiyor. Dönüşten sonra tahmini konumdan sabit hedefe yeni düz hat çizilir. Başlangıç sapması 240 tiki veya doğrultu farkı 10°’yi aşarsa görev durur. Son yaklaşmada yön hesabı için 400 tik ileriye bakılır. Fren mesafesi ve varış denetimi gerçek hedef koordinatlarını kullanır.

## Sürüş gücü ve kayıtlar

Düz sürüşte güç sınırı 0,65, IMU dönüşlerinde 1,0’dır. Bu değer motor torku ölçümü değildir. Hız hatası ve kalan mesafe komutu belirler. Tahmini frenleme, sınırlı son düzeltme ve duruş kontrolleri korunur. [19 Aralık hız ve fren kayıtları](straight-tick-test.md) önceki sürümlere aittir. Yeni ayarın fiziksel duruşu ve park süresi henüz doğrulanmadı. Kalıcı mesafe profili değişmez.

USB üzerinden son başarısız SAFE AUTO hareket kaydını almak ve son satırını görmek için `./scripts/latest-auto.sh --failed-safe` çalıştırın. Son satırdaki ABORT nedenini ve hemen önceki evre, enkoder, yön ve güç kayıtlarını birlikte değerlendirin.

## Erken duruş düzeltmesi

SAFE-AUTO-004 ile P1, Point2 ve PARK düz sürüşlerinde fren sonrası 250 ms hareketsizlik beklenir. Robot hedefin 40 tikten fazla gerisinde ve en çok 200 tik uzağındaysa, başlık ve sensörler geçerliyken hat yönünde hassas yaklaşma yapılabilir. Aşırı geçişte geri manevra yoktur. Varış için hat üzerindeki tahmini uç nokta hatası yine en fazla 40 tik olmalıdır.

İki deneme toplam 3 saniyeyi ve ilk eksik mesafe artı 40 tiki aşamaz. Etap ve 29 saniyelik görev süreleri sıfırlanmaz. Yalnız hassas yaklaşmada azami komut 0,55 ve hız hedefi en çok 200 tik/sn. Bunlar denetleyici sınırlarıdır. Yeni fiziksel ölçüm yapılmadı. Kayıtlarda `phase=Precision approach`, `tps` ve `signedRemainingTicks` alanlarını izleyin.

5a1dc72 sürümünün 1797705933995 oturumu 3664 ms'de P1'de 93,17 mm artık mesafeyle sona erdi. JVM testi 19 kayıtlı enkoder ve IMU örneğini aralarına birer doğrusal ara örnek ekleyerek oynatır. Son kayıt sonrasındaki hareket simülasyondur.

## Kurulum

```bash
./gradlew test assembleDebug
adb devices -l
adb -d shell getprop ro.product.model
adb -d install -r TeamCode/build/outputs/apk/debug/TeamCode-debug.apk
```

USB hedefinin Control Hub olduğunu doğrulayın. SAFE AUTO sürüş profili `/sdcard/FIRST/itobot-auto/safe-drive-v1.txt` içinde kalır. RC yeniden başlatıldığında otomatik yüklenir. Son MEASURE kaydını ve son satırını almak için `./scripts/latest-auto.sh --measure` çalıştırın. En son dosyayı USB üzerinden almak için her STOP sonrasında yazıcının kapanmasını bekleyip `./scripts/latest-auto.sh` çalıştırın. Sonraki INIT ayrı dosya açar.

## Saha kullanımı

**ITOBOT: SAFE AUTO → INIT → START**. DS AUTO sayacı 30 s. Kırmızı başlangıç yerleşimi, dört ön yük ve dönüşler dahil boş güzergâh gerekir. INIT donanımları açar ve kalıcı 265 mm / 387,75 tik profilini okur. Mod seçimi, tuş kombinasyonu veya yeni MEASURE yoktur. FTC STOP veya B keser. Terminal sonuç STOP’a kadar ekranda kalır.

- P1, Point2 ve PARK ayrı düz hatlardır. IMU yönü süreklidir. Dönüşte üç enkoder ayrı izlenir. Ön tekerlerin ortak hareket sınırı 40 tik + ortalama mutlak ön teker yolunun %6’sı, en çok 180 tiktir. Teker başına sınır 3000 tiktir. Bunlar yazılım sınırlarıdır. Merkez kayması ve gerçek saha konumu belirsizdir. PARK sonrasında ek dönüş yoktur.
- f35c582 sürümünün 1797710441905 oturumunda RED SCORING hizalaması tamamlandı. Geçmiş atış profili olmadığı için atıcı kapalı kaldı. DEPART 11235 ms’de başladı, 16335 ms’de hedef 154,755° iken 157,843° ile durdu. Duruş ve son düzeltme tamamlandıktan sonra DEPART ve CORNER için görev düzeyinde 4° kabul edilir. Arka dönüşün 3° sınırı, IMU denetleyicisi ve hareket korumaları değişmedi. Park dönüşü güncel durulmuş IMU yönünden hesaplanır.
- Main ve SON SON SON TELEOP atıcıyı %95 güçte çalıştırır. Main’de 2,5 s sonra RT iki besleme motorunu birlikte açar. RT bırakıldığında atıcı dönmeye devam eder.

## SAFE AUTO atış sırası

1. P1, REAR_TURN ve AIM boyunca iki atıcı, intake ve feeder kapalı kalır. AIM için üst sınır 5 s, ilk hedefi bulmak için 3 s’dir. Yalnız RED SCORING kabul edilir.
2. Kamera hizalaması ve hedef kilidi tamamlanınca, şasi en az 250 ms durmuşken sürüş çıkışlarına sıfır yazılır. SPINUP girişinde iki atıcıya bir kez %90 açık çevrim komutu verilir. Mil hızı ölçülmez.
3. İki motor komutundan itibaren 2500 ms beklenir. Ardından en az 150 ms’ye yayılmış en az üç farklı yeni kareyle hizalama doğrulanır. Kare yaşı en çok 100 ms olabilir. SPINUP, kilit doğrulaması dahil en çok 3200 ms sürer.
4. SHOOT sırasında intake ve feeder birlikte çalışır. İlk beslemeden itibaren en çok 5 s içinde, her biri 550 ms hedefli en fazla dört deneme yapılır. Her denemeden sonra kilit yenilenir. Parça çıkış sensörü yoktur. PULSES_COMPLETE yalnızca komutları sayar.
5. Hedef kaybı, kamera veya atış hatası tüm atış çıkışlarını kapatır. Şasi hareketliyse duruşu doğrulamak için en fazla 1 s beklenir. Duruş doğrulanırsa güncel IMU yönünden DEPART → P2 → CORNER → PARK izlenir. Kritik sürüş, IMU veya enkoder hatası, duramama, FTC STOP, B veya START’tan itibaren 29 s sınırı görevi keser.

## PARK için ayrılan süre

1797715550645 oturumunda P1’in ilk sürüşü ve duruşu 295–2461 ms arasındaydı. Hassas yaklaşma dahil P1 3913 ms’de bitti. İki park hattının ilk sürüşleri için 2 × 2166 ms ve P1’in iki katını aşan yaklaşık 1716 tik için 800 tik/sn üzerinden 2145 ms hesaplanır. Toplam yuvarlanarak 6500 ms alınır.

Aynı kayıtta arka dönüş 6469 ms sürdü. Orta bölümde yön yaklaşık 40°/s değişti. Bu hızla 180° için 4500 ms gerekir. Önceki 4553 ms’lik yaklaşık 116° çıkış dönüşü de dikkate alınarak iki daha kısa dönüşün kalkış ve duruşlarına toplam 3000 ms ayrılır. Kalan dönüş açıları güncel IMU yönü ve nominal hat yönlerinden hesaplanır. Nominal 107,77° için toplam park payı yaklaşık 12,2 s’dir. Kayıtta `parkReserveMs` izlenebilir. Hassas yaklaşmalar ve kayma süreyi uzatabilir. Bu tahmin sahada PARK süresini garanti etmez.

Park payı dışında hızlanma, yeni kilit, bir tam besleme ve 100 ms komut payı kalmıyorsa atış atlanır. Sonraki her deneme için de en az 650 ms kalmalıdır.

## a001628 oturumu ve tekrar testi

1797715550645 oturumunda AIM 10382 ms’de başladı. 12592 ms’de sol komut −%2,63 ve RL 1586 idi. 12729 ms’de RL 1594 iken `Reversed vision encoder 2` ile görev kesildi. Mekanik neden kesinleşmedi. İnce dönüşün ilk 200 ms’sinde önceki güç en çok %20 ise ters yönde en fazla 10 tik tolere edilir. Sonrasında veya daha yüksek güçte 5 tik sınırı uygulanır. Her tekerin en ileri konumundan geri hareketi izlenir. Sabit kalan bir okuma yeni ters hareket sayılmaz. Sıkışma, ani enkoder sıçraması, ters IMU yönü ve yol sınırları ayrıca denetlenir.

`SafeAutoReplayTest` AIM ve END satırlarını kullanır. Kayıtlar arasındaki sürüş örnekleri ve kamera kareleri simüle edilir. END satırında hedef verisi yoktur. Test son hedef açısını korur ve sekiz tiki son örnekte uygular. Yeni sürümle fiziksel atış ve PARK henüz doğrulanmadı.

## e49738e koşusu ve tekrar testi

1797711089977 oturumunda P1 4016 ms’de, arka dönüş 10389 ms’de tamamlandı. Atıcı yazılımı 7318 ms’de etkin görünüyordu. 7554 ms’de `Invalid/reversed right encoder` hatası kaydedildi. Ham hız ve sayaç farkı kaydedilmediği için alt neden belirsiz. Bu eski oturum kapalı çevrim denetleyicisini kullanıyordu. Geçici açık çevrimde kayıtlar `shaftFeedback=off` ve motor güç komutlarını gösterir.

Eski ileri çıkış dönüşü 4553 ms sürdü. 17479 ms’de Point2’ye tahmini 87 mm kala `Unsafe recovery heading` görevi durdurdu. SafeAutoReplayTest kaydedilen enkoder, IMU ve frenleme evrelerini ara örneklerle oynatır. Eski Point2 yaklaşması ayrıca kendi başlangıç koordinatlarında sınanır. Yeni dönüşten sonraki hareket, sağlıklı mil ve hedef tepkileri simülasyondur. Gerçek atış ve PARK doğrulanmadı.
