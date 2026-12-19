# ITOBOT: SAFE AUTO

Kırmızı taraf için tek atış noktası. Başlangıç (58.924, 7.7911, 90°), P1 (58.7151, 29.1077, 90.5613°), Point2 (32.6338, 41.4057, 154.755°), PARK (10.9649, 97.3269, 111.1808°). Konumlar inç. Üç düz hattın toplamı 2.797190 m. P1’de şasi −89.4387° yönüne döner. Kamera düzeltmesi eski optik merkeze bir kez uygulanır. Kabul edilen atış ekseni bu çerçevede ölçülür.

P1’den nominal çıkış için durarak yapılan dönüşlerin mutlak toplamı aşağıdadır. Son PARK yönü dahildir.

| P2 | P3 | Toplam |
|---|---|---:|
| İleri | İleri | 159.3805° |
| Geri | İleri | 200.6195° |
| İleri | Geri | 432.2321° |
| Geri | Geri | 287.7679° |

P2 geri yönü −25.245° ilk dönüşü kısaltır. Point2 ve PARK dahil en kısa nominal seçenek ileri/ileri. Yazılım yalnız ileri/ileri sürer. Görüş düzeltmesi sıralamayı değiştirse bile doğrulanmamış geri sürüşe geçilmez.

## Sürüş gücü ve kayıtlar

SAFE-AUTO-003 sürüş ve ortak IMU/görüş dönüşlerinde 1,0 normalize komuta izin verir. Bu değer motor torku ölçümü değildir. Hız hatası ve kalan mesafe komutu belirler. Tahmini frenleme, sınırlı son düzeltme ve duruş kontrolleri korunur. [19 Aralık hız ve fren kayıtları](straight-tick-test.md) önceki sürümlere aittir. Yeni ayarın fiziksel duruşu ve park süresi henüz doğrulanmadı. Kalıcı mesafe profili değişmez.

USB üzerinden son başarısız SAFE AUTO hareket kaydını almak ve son satırını görmek için `./scripts/latest-auto.sh --failed-safe` çalıştırın. Son satırdaki ABORT nedenini ve hemen önceki evre, enkoder, yön ve güç kayıtlarını birlikte değerlendirin.

## Erken duruş düzeltmesi

SAFE-AUTO-004 ile P1, Point2 ve PARK düz sürüşlerinde fren sonrası 250 ms hareketsizlik beklenir. Robot hedefin 40 tikten fazla gerisinde ve en çok 200 tik uzağındaysa, başlık ve sensörler geçerliyken ileri yönde hassas yaklaşma yapılabilir. Aşırı geçişte geri manevra yoktur. Varış için hat üzerindeki tahmini uç nokta hatası yine en fazla 40 tik olmalıdır.

İki deneme toplam 3 saniyeyi ve ilk eksik mesafe artı 40 tiki aşamaz. Etap ve 29 saniyelik görev süreleri sıfırlanmaz. Normal güç sınırı 1,0 kalır. Yalnız hassas yaklaşmada azami komut 0,55 ve hız hedefi en çok 200 tik/sn. Bunlar denetleyici sınırlarıdır. Yeni fiziksel ölçüm yapılmadı. Kayıtlarda `phase=Precision approach`, `tps` ve `signedRemainingTicks` alanlarını izleyin.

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
- 2ddadde sürümünün 1797709344921 oturumunda P1 hatası 14,39 mm idi. 6131 ms’de REAR_TURN başladı. 6266 ms’de dönüş komutu verilmeden sağ atıcı enkoderi Invalid/reversed right encoder hatası üretti. Kayda ham mil hızı veya sayım farkı yazılmamıştı. SAFE AUTO artık mil hazırlığını arka dönüş bitip RED SCORING alınıncaya kadar başlatmaz. İlk düşük hız örnekleri 50 ms arayla alınır. Başlangıçta tek bir sıfıra yakın ters örnekte güç kesilir ve yeni örnek beklenir. Devam eden ters hareket, geçersiz hız, mil durması ve aşırı hız kritik hatadır.
- Geçerli dört topluk önceki SAFE profili veya doğrulanmış PRELOAD ayarları varsa sağ enkoderle iki motor 3400 tik/sn hedefinde kontrol edilir. Besleme yalnız güncel RED SCORING kilidi, duruş, uygun menzil ve hazır mil ile açılır. Intake ve feeder birlikte çalışır. Kilit veya hız kaybında kesilir.
- Hub’da kayıtlı besleme profili yoktu. PRELOAD için doğrulanmış nişan ekseni, menzil, tek top besleme süresi ve iki top arasındaki asgari süre eksik. Böyle bir durumda robot hizalamayı dener ve atıcıyı çalıştırmadan parka geçer. Kamera kaybı ve atış süresi aşımında da sürüş sağlıklıysa PARK denenir. Ölçülmüş park payı bulunmayınca 15 s ayrılır. AIM en çok 6 s, görev START’tan itibaren en çok 29 s.
