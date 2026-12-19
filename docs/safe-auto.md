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

## Tek kontrollü saha koşusu

1. Robotu yukarıdaki START konumuna, şasi 90° olacak şekilde yerleştirin. Arka kamera ve atıcının dönüş alanı dahil rotayı boşaltın. Ön ToF doğrulanmadı. Maçta dört POLLEN başlangıçta robota temas etmeli. Beslenebilir sayı ile temas sayısı farklı olabilir. [FIRST BIOBUZZ, G304, G401, G407 ve G417](https://ftc-resources.firstinspires.org/ftc/game/cm-html/BIOBUZZ%20Competition%20Manual%20-%20TU04.htm) ve güncel etkinlik kurallarını uygulayın.
2. Maç dışında **ITOBOT: SAFE AUTO → INIT → OPERATOR**. Gamepad 1 ↑/↓ ile gerçekten beslenebilen ön yükü girin (1–4). ←/→ mod değiştirir. Kayıtlı profil 265 mm, 387,75 tik, 0,0006834300451321728 m/tik. Dosya ve ölçüm kaydı yoksa aynı doğrulanmış profil önerilir. Bozuk veya kesilmiş ölçüm otomatik geçilmez. X ile MEASURE seçmeye gerek yok.
3. Güzergâhı, dizilimi ve yükü kontrol edin. RT basılıyken Y'ye basın, bırakın, READY bekleyin. READY PARK ONLY kameranın kullanılamadığını ve atış yapılmayacağını bildirir. START sonrası önce tuşlar serbestken bekleyin, sonra LB+RB+A'yı bitişe kadar basılı tutun. Birini bırakmak, B veya FTC STOP durdurur.
4. P1 arka dönüşünde ortak mil hızlanır. İki motoru sağ enkoderle 3400 tik/sn hedefinde kontrol eder. AIM sırasında güncel RED SCORING kilidini ve mil hızını bekleyin. Ekranda “Verify range + axis” görünce hedefin yukarı bakan doğru hücre, mesafe ve eksenin güvenli olduğunu kontrol edin. Her top için RT'ye yeniden basın ve bir top çıkar çıkmaz bırakın. Intake ve feeder birlikte çalışır. Kilit veya hız düşerse ikisi de kesilir. Kesilmiş deneme envanterden düşer. ↓ atışı kesip parka geçer.
5. Yeni OPERATOR koşusu önceki kabulü siler. Tüm darbeler kesintisiz tamamlanır ve PARK ile COMPLETE görülürse uygulama bir kabul adayı kaydeder. STOP → aynı OpMode → INIT. Ekrandaki oturumu, sayıyı, mesafeyi, RT sürelerini, araları ve park payını kontrol edin. **Yalnızca her basışta tek isabet, güvenli dönüşler ve doğru fiziksel PARK gördüyseniz LB+Y** ile onaylayın. Aksi halde onaylamayın. Yazılım fiziksel top çıkışını, isabeti ve gerçek saha konumunu algılamaz.

## Maç

Aynı yazılım ve mesafe profiliyle kabul edilmiş koşu varsa INIT sırasında AUTO ve onaylı sayı seçilir. Aynı yük ve yerleşimi kontrol edin. DS AUTO sayacı 30 s. RT+Y ile onaylayıp bırakın. READY → START. Maç sırasında gamepad kullanmayın. Acil durumda FTC STOP kullanın. Donanım veya saha değiştiyse OPERATOR ile yeniden doğrulayın.

- AUTO her besleme için operatörün kaydedilen komut süresini ve en az kaydedilen arayı kullanır. Yalnızca besleme sırasında gözlenen düzeltilmiş mesafe aralığında, taze görüntü, duruş ve hazır mil ile çalışır. Kamera düzeltmesi 120 mm arkaya ve 120 mm yukarı montaj değişimini bir kez hesaba katar.
- Süre START ile başlar. 1797706559123 kaydında ilk P1 örneği 2348 ms, REAR_TURN başlangıcı 5666 ms idi. OPERATOR için 15 s park payı planlama tahminidir. AUTO için kontrollü koşudaki çıkıştan PARK duruşuna kadar geçen süreye 1 s pay eklenir. AIM en çok 6 s, görev en çok 29 s. Görüş veya süre kaybında sağlıklı sürüşle PARK denenir. Motor, enkoder, IMU veya kritik mekanizma hatası ABORT ile tüm çıkışları keser.
- P1, Point2 ve PARK kendi hat başlangıcına göre izlenir. IMU yönü süreklidir. Dönüş sırasında FL, FR ve RL ayrı ayrı izlenir. İki ön tekerin ortak hareket sınırı 40 tik + ortalama mutlak ön teker yolunun %6’sı, en çok 180 tiktir. Teker başına sınır 3000 tiktir. Bunlar yazılım sınırlarıdır. Yan kayma ve gerçek merkez hareketi belirsizdir. Hat tahmini küresel konum doğruluğu sağlamaz. PARK sonrasında ek dönüş yoktur.
- DRIVE isteğe bağlı yüksüz sürüştür. Kabul için gerekmez. Terminal sonuç STOP'a kadar görünür. PULSES_COMPLETE komutların tamamlandığını bildirir. Fiziksel kabul henüz yapılmadı.
