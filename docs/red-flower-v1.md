# ITOBOT: RED FLOWER V1

Experimental grubunda START ile RED DIRECT SHOOT hemen ateşler. Şasi 270°, arka atıcı RED AUDIENCE yönünde olmalı. Kamera INIT sırasında ayrı iş parçacığında başlar. İlk atış için görüntü gerekmez. İki motor %90 güçte 3000 ms hızlanır. Sonraki 6000 ms boyunca intake ve feeder %100 çalışır. Sürüş durur. **Bu sürüm fiziksel robotta ilk atıştan sonra tüm motorları durdurur.** Hareket ve lift kapalıdır. Saha onayı yoktur.

## İz ve süreler

Pedro inç koordinatları, +X ekseninden saat yönünün tersine şasi açısı. Başlangıç (58.924, 7.7911). Mesafeler noktalardan hesaplanır. FL/FR/RL ölçeği 387.75 tik / 265 mm. Dönüşte aynı şasi yönüyle karşıt boyuna komut kullanılır. Ek park yoktur.

| Varış | X | Y | Mesafe (inç) | Şasi (°) | Gidiş / dönüş | Gidiş / dönüş simülasyonu (s) |
|---|---:|---:|---:|---:|---|---|
| P1 | 58.7151 | 29.1077 | 21.317624 | 270.561473 | geri / ileri | 2.28 / 2.28 |
| P2 | 30.8460 | 29.4873 | 27.871685 | 179.219633 | ileri / geri | 2.62 / 2.56 |
| P3 | 30.6303 | 47.2698 | 17.783808 | 90.694958 | ileri / geri | 2.28 / 2.32 |
| P4 | 16.0297 | 46.91530930817946 | 14.604903 | 181.390822 | ileri / geri | 2.16 / 2.12 |

FlowerV1Test her 20 ms'de tam güçte 32 tik, doğrusal hız hatasının %22'si kadar hız değişimi ve sağ-sol güç farkı başına 0.03 radyan varsayar. Gidişte P1/P2/P3 pivotları 2.54/2.50/2.62 s, dönüşte P3/P2/P1 pivotları 2.60/2.50/2.54 s sürer. Testte her servo beklemesi 400 ms, intake ön çalışması 150 ms (örnekleme ile 160 ms), konum toleransı 2 inç varsayılmıştır. Bunlar fiziksel kalibrasyon değildir.

İlk atışla P3 pivot sonu 23.84 s. Kalan 5.16 s, DOWN ve giriş/çıkış için ayrılan 5.40 s'nin altında kalır. Bu yüzden 29 s bütçeli simülasyon P3'te lift açmadan biter. Tüm bacaklar ayrıca gidiş ve dönüş saatleri ayrılarak sınanır. Sürelerin toplamı ilk görüntü değerlendirmesine kadar yaklaşık 43.90 s. Simüle dönüş (58.6684, 7.1378) duvar sınırını aştığı için ikinci atış engellenir. Ayrı konum testleri ikinci atışı ve süre kısaltmasını doğrular. Gerçek saat sıfırlanmaz. Motor kapatma payı 150 ms, ikinci besleme üst sınırı 6000 ms. Bu tahminler sahada doğrulanmadı.

## Fiziksel kabul

* 15.5822 × 16 inç gövde ve 6 × 6 inç FLOWER kutusu modelinde (11.9188, 46.8155) hedefi 2.0642 inç çakışma yaratır. Eski deneyin (16.0297, 46.0005) X değeri yeni yaklaşma doğrusuna taşındı. P4'te gövde ile duvar arasında 8.0467, FLOWER ile 2.0467 inç kalır. Liftin erişimini, alt açıklığı ve POLLEN alımını ölçün. 14.6049 inç geri yol eski 5.85 inç çıkış mesafesini aşar. Eski deney yeni açıklığı doğrulamaz.
* P3 pivotu bitince DOWN, bekleme ve intake başlar. Dönüşün tamamında DOWN ve intake açık, feeder kapalı kalır. Erken kaldırma yoktur. P3/P2/P1 dönüşlerinde muhafazakâr tam daire sınırları sırasıyla 17.450/28.293/13.285 inçtir. Gövde yarıçapı 11.167 inç. Açık lift, kamera, kablolar, kayma ve konum hataları dahil gerçek süpürmeyi doğrulayın.
* START'ta 270° ile nominal ön açıklık sıfırdır. 270.561473° ile köşe 0.0780 inç taşar. ±12° nişan dönüşü 1.4930 inç ek boşluk gerektirir. Açık liftle son yaklaşma, duruş, kaldırma ve hedefleme açıklığını çözmeden hareketi açmayın. Yazılımdaki son konum denetimi çarpışma sensörü değildir.
* DOWN 0.0 ve UP 1.0 için 500–2500 µs PWM kullanılır. Yük altında iki yönde bekleme süresini ölçün. PWM ve komut bilgisi fiziksel konumu göstermez. [G407](https://ftc-resources.firstinspires.org/ftc/game/manual-11) için ilk atıştan kalanlar dahil aynı anda en çok dört parça kontrolünü fiziksel olarak doğrulayın. Sayaç sensörü yoktur.
* FlowerCycle.Acceptance içindeki hareket izinleri ve ölçüler boş gelir. Dönüşte eşzamanlı atıcı ve görüntüsüz atış ayrı ayrı kapalıdır. Bunlar için elektrik yükü, mekanik açıklık ve odometri/IMU hata sınırlarını doğrulayın. Görüntüyle son hizalama yalnız taze RED AUDIENCE gözlemiyle yapılır. Hedef kaybında dönüş durur. B, FTC STOP, akım, sensör, hareket ve zaman hatalarında motorlar kapatılır.
