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
- Kamera hazırsa P1 duruşundan sonra arka dönüş başlarken iki atıcı motoru %90 sabit güçle çalışır. Geçici Legacy açık çevrim seçimi her koşuda doğrudan uygulanır. En az 2,5 s sonra, robot durmuşken ve taze RED SCORING kilidi varken intake ve feeder birlikte açılır. Mil hızı ölçülmez. Hub aşırı akım uyarısı veya motor kanalı hatası atışı durdurur. Sıkışma ya da hasar fark ederseniz derhal FTC STOP kullanın.
- Main ve SON SON SON TELEOP aynı atıcıyı %95 güçte çalıştırır. Main’de 2,5 s sonra RT iki besleme motorunu birlikte açar. RT bırakıldığında atıcı dönmeye devam eder.
- İlk beslemeden itibaren 5 s içinde en fazla dört deneme yapılır. 550 ms komut süresi geçici bir sınırdır. TeleOp kaydında 544 ms açık kalan RT komutu vardır. Tek parça geçiş süresi ölçülmedi. Hız düşerse iki besleme çıkışı kesilir ve o deneme tüketilir. Yeni deneme için tekrar kilit ve hız gerekir. Parça çıkışını ölçen sensör yoktur. Dört ön yük dışında parça alınmamalıdır. PULSES_COMPLETE yalnızca komutları sayar.
- Sabit PARK rezervi yoktur. Besleme bittiğinde tüm üst mekanizmalar kapanır. Kamera, atıcı veya besleme hatasında sürüş sağlıklıysa PARK denenir. Kritik sürüş, IMU veya enkoder hatasında, mekanizmalar güvenle kapatılamazsa ya da START’tan itibaren 29 s dolduğunda görev durur.

## e49738e koşusu ve tekrar testi

1797711089977 oturumunda P1 4016 ms’de, arka dönüş 10389 ms’de tamamlandı. Atıcı yazılımı 7318 ms’de etkin görünüyordu. 7554 ms’de `Invalid/reversed right encoder` hatası kaydedildi. Ham hız ve sayaç farkı kaydedilmediği için alt neden belirsiz. Bu eski oturum kapalı çevrim denetleyicisini kullanıyordu. Geçici açık çevrimde kayıtlar `shaftFeedback=off` ve motor güç komutlarını gösterir.

Eski ileri çıkış dönüşü 4553 ms sürdü. 17479 ms’de Point2’ye tahmini 87 mm kala `Unsafe recovery heading` görevi durdurdu. SafeAutoReplayTest kaydedilen enkoder, IMU ve frenleme evrelerini ara örneklerle oynatır. Eski Point2 yaklaşması ayrıca kendi başlangıç koordinatlarında sınanır. Yeni dönüşten sonraki hareket, sağlıklı mil ve hedef tepkileri simülasyondur. Gerçek atış ve PARK doğrulanmadı.
