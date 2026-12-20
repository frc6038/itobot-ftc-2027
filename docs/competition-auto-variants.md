# BIOBUZZ otonom seçenekleri

Operatörün fiziksel olarak doğruladığı sürüm `4b9a3c60019730315ee8001c2cba227383fcd184` üzerindeki **ITOBOT: TIMED AUTO**. Bu bilgi eski V3 belgesindeki deneme durumunu günceller. Yeni seçenekler fiziksel kabul bekliyor. Driver Station'da 30 saniye zamanlayıcıyla INIT → START kullanılır. Ek onay yok. STOP ve 29 s sınırı korunur.

## ITOBOT: RED DIRECT SHOOT

**START ile atıcılar hemen çalışır.** Kırmızı seyirci duvarında nominal pivot (58.924, 7.7911) inç. X kırmızı seyirci köşesinden maviye doğru ölçülür. Şasi önü seyirci duvarına temas eder ve −Y yönüne bakar (270°). Arkadaki atıcı +Y yönünde RED AUDIENCE hücresine bakar. Atış yönünü maçtan önce fiziksel olarak ayarlayın. IMU başlangıcı 270° kabul edilir. Yanlış yerleşimi otomatik düzeltmez. Kamera, hücre denetimi veya düğme onayı yoktur.

INIT → START ile sürüş sıfırda tutulur. İki atıcı %90 açık çevrimde 3000 ms hızlanır. Sonraki 6000 ms boyunca atıcılar çalışırken intake ve feeder birlikte %100 çalışır. Süreler başarılı çıkış yazımından itibaren ölçülür. Üç mekanizma da kapanınca şasi geri gider. Atışta 3° üzeri yön kayması görevi keser. STOP, B, kanal, aşırı akım ve 29 s sınırı korunur.

| Faz | Sürekli şasi açısı | Güç | Hareket + fren (ms) |
|---|---:|---:|---:|
| START → P1 geri | 270.5613° | −0.64 | 1170 + 450 |
| DEPART sola | 334.755° | +0.60 | ≤3100 + 300 |
| P1 → P2 geri | 334.755° | −0.63 | 1480 + 450 |
| CORNER sağa | 291.1808° | −0.60 | ≤2700 + 300 |
| P2 → PARK geri | 291.1808° | −0.60 | 2400 + 450 |

Noktalar aşağıdaki IDENTITY satırıyla aynıdır. P1'de REAR_TURN yoktur. Nominal toplam üst sınır 21800 ms, döngü ve yazım gecikmeleri hariç. Gerçek atış mesafesi P1'den daha uzundur. İsabet, geri sürüş süresi ve park fiziksel kabul bekliyor.

[Başlangıç kuralı G304](https://ftc-resources.firstinspires.org/ftc/game/manual-11) için duvar teması ve dört ön yük dahil gerçek yerleşimi kontrol edin. Modelde ön erişim 7.7911 inç olduğunda duvara temas var. Ön erişim 8 inç ise aynı pivotta taşma olur. Gerçek gövde, ön çıkıntılar ve arka kamera ölçülmeden yerleşim doğrulanamaz.

## Driver Station

| Atış | Yalnız park | Başlangıç duvarı | Dönüşüm | Yakın küme (yalnız atış) | Durum |
|---|---|---|---|---|---|
| ITOBOT: RED NORMAL | ITOBOT: RED PARK | Seyirci | IDENTITY | RED AUDIENCE 34–37 | Saha testi |
| ITOBOT: BLUE NORMAL | ITOBOT: BLUE PARK | Skor masası | BOTH | BLUE SCORING 42–45 | Saha testi |
| ITOBOT: RED MIRROR | ITOBOT: RED PARK MIRROR | Skor masası | Y + başlangıç ofseti | RED SCORING 30–33 | Saha testi |
| ITOBOT: BLUE MIRROR | ITOBOT: BLUE PARK MIRROR | Seyirci | X + başlangıç ofseti | BLUE AUDIENCE 38–41 | Saha testi |

MIRROR seçiminde INIT ekranı koşullu atışı ve beklenen kümeyi gösterir. Uygun hedef bulunamazsa robot park rotasına devam eder. Kamerasız çalıştırmak için PARK MIRROR seçin.

**Diğer ITOBOT otonomları** — TIMED AUTO, SAFE AUTO ve Auto Competition kırmızı rota kullanır. Auto Preload sabit kırmızı atıştır. Flower Maneuver Test yerel manevra içindir. Competition Path Dry Run kırmızı rota kullanır. Vision Cross Test ve kuru koşudaki küme seçimi geometriyi yansıtmaz. Navigation Path Test, Straight Tick Test ve Motion Sequence Test hareket tanılarıdır. Bu grupta ayrı kayıtlı aynalı saha rotası yoktur. Deneysel seçeneklerin mevcut kilitleri korunur.

## Koordinatlar

[Resmî saha, şekil 9-2, 9-8, 9-12 ve 9-17](https://ftc-resources.firstinspires.org/ftc/game/manual-09) ile depodaki Route, TimedRoute ve docs/HARDWARE.md karşılaştırıldı. Nominal 144 × 144 inç planda orijin kırmızı seyirci köşesi, +X maviye, +Y skor masasına, açı +X'ten saat yönünün tersine. Bu eşleştirme kırmızı başlangıç, P1 atış doğrultusu ve kırmızı park konumuyla tutarlı. V3 mutlak konum ölçmez.

NORMAL ve PARK aynı izi izler. Son iki satır MIRROR ve PARK MIRROR için ortaktır. Üçlüler (x, y, yol açısı °). P2 ve PARK geri sürülür. Son üç sütun kesintisiz şasi hedefleridir.

| Dönüşüm | START | P1 | P2 | PARK | Arka dönüş | DEPART / P2 | CORNER / PARK |
|---|---|---|---|---|---:|---:|---:|
| IDENTITY | 58.924, 7.7911, 90 | 58.7151, 29.1077, 90.5613 | 32.6338, 41.4057, 154.755 | 10.9649, 97.3269, 111.1808 | 270.5613 | 334.755 | 291.1808 |
| BOTH | 85.076, 136.2089, 270 | 85.2849, 114.8923, 270.5613 | 111.3662, 102.5943, 334.755 | 133.0351, 46.6731, 291.1808 | 450.5613 | 514.755 | 471.1808 |
| RED PARK MIRROR | 60, 136.2089, −90 | 59.7911, 114.8923, −90.5613 | 32.6338, 102.5943, −155.636926 | 10.9649, 97.3269, −166.337215 | −270.5613 | −335.636926 | −346.337215 |
| BLUE PARK MIRROR | 84, 7.7911, 90 | 84.2089, 29.1077, 89.4387 | 111.3662, 41.4057, 24.363074 | 133.0351, 46.6731, 13.662785 | −90.5613 | −155.636926 | −166.337215 |

270.5613° ile −89.4387° aynı yönü gösterir. X için (144−x, y, 180−θ), Y için (x, 144−y, −θ), BOTH için (144−x, 144−y, θ+180). NORMAL dönüşümleri ve V3 hareket profili korunur.

### MIRROR yerleşimi ve süre tahmini

Önerilen x=58.924 ve x=85.076 başlangıçlarında 16 inç genişlik varsayımıyla FLOWER kutusuna 0.076 inç taşma var. START ve P1 aynı yönde 1.076 inç merkeze kaydırıldı. İlk doğru, başlık ve güç profili korundu. P2 önerildiği gibi kaldı. Parkı ittifak belirler. P2 ve PARK için şasi açısı atan2(−Δy, −Δx) ile bulunur ve önceki kesintisiz açıya en yakın değer seçilir. Arka dönüş −180°, çıkış −65.075626°, köşe −10.700289° olur. Üçü de saat yönündedir. Çıkış ve köşe freninden sonra 5° üstü hata sürüşü keser. V3'ün 18° eşiği bu küçük köşenin tamamen kaçırılmasını yakalamaz.

| Faz | Güç | Hareket üst sınırı (ms) | Fren (ms) |
|---|---:|---:|---:|
| DRIVE_P1 | +0.64 | 1170 | 450 |
| REAR_TURN | −0.58 | 6000 | 300 |
| DEPART | −0.60 | 3100 | 300 |
| DRIVE_P2 | −0.63 | 1520 | 450 |
| CORNER | −0.60 | 2700 | 300 |
| PARK | −0.60 | 1080 | 450 |

[V3 ölçüm kaydı A](timed-auto.md) geri sürüşlerde 1393 ms / 987.5 tik ve 2244 ms / 2054.75 tik veriyor. 387.75 tik / 0.265 m ile 0.757227 m ve 0.566418 m hedefleri yaklaşık 1108 ve 829 tiktir. 460 ms doğrusal kalkış ile son 300 ms yarı güce iniş tam güç eşdeğerinden 230 + 75 = 305 ms götürür. Aynı rampayı varsayarak ilk tahmin 305 + (ölçülen ms − 305) × hedef tik / ölçülen tik olur. Yaklaşık 1526 ve 1087 ms sonuçları 20 ms adımına yuvarlandı. V3 nominal mesafe ve süre oranları aynı yöntemle 1520 ve 1084 ms veriyor. Gerçek fren kayması, batarya, yük ve geçmiş güç farkı ölçülmeli. Bu süreler fiziksel kalibrasyon bekliyor.

Frenler dahil sürüşün nominal üst sınırı 17820 ms. P1 arka dönüşünden sonraki park bölümü en fazla 9900 ms sürer. Döngü ve donanım gecikmeleri bu tahminlere dahil değildir.

### MIRROR koşullu atış

Standart başlangıçta yakın RED SCORING ve BLUE AUDIENCE hücreleri aşağıdadır. Bu durumda atış beklenmez. Robot yalnız kendi tarafındaki yakın hücre yukarı döner ve P1'den geçerli bir gözlem alınırsa hizalamayı dener. Karşı yüzdeki hücreye yönelmez. Ek yaklaşma veya arama hareketi yoktur. Kamera kullanılamazsa doğrudan DEPART başlar. Görüntü akışı varken geçerli hedef yoksa robot sabit bekler. AIM en fazla 2200 ms sürer ve kalan süre yetersiz olduğunda erken biter.

MIRROR atıcısı START'tan itibaren en geç 7700 ms içinde başlayabilir. 29000 ms toplam süreden 12000 ms park, 3000 ms hazırlık, 6000 ms besleme ve 300 ms döngü/yazım payı ayrılır. Şasi durduktan sonra atıcı komutundan hemen önce süre ve son hizalama karesinin yaşı tekrar denetlenir. Süre yetersizse veya kare 100 ms'yi aştıysa atış atlanır. Atış başladığında sonraki hedef kaybı beslemeyi kesmez. V3 şasi hareketi, arıza, STOP ve 17000 ms park rezervi kontrolleri sürer. NORMAL zamanlaması değişmedi.

## Saha ve görüş

[Oyun kitabı 10.3.1, şekil 10-2 ve PARK](https://ftc-resources.firstinspires.org/ftc/game/manual-10) başlangıçta kırmızı seyirci ve mavi skor masası hücrelerinin yukarı baktığını gösterir. V3 sabit RED SCORING bekler. RED NORMAL resmî dizilişi esas alır. Antrenman sahasında farklı diziliş varsa beklenen hücre görünmeyebilir. FTC SDK 12.0.0 AprilTagGameDatabase ve [FIRST küme rehberi](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html) ile eşleme kontrol edildi. VisionPortalVisionIO yalnız doğru ittifakta, tek uygun küme, |roll| < 90° ve en fazla 100 ms yaş koşullarında gözlem verir. AIM ayrıca yakın hücre kimliğini ve V3 açı, mesafe, zaman sınırlarını arar. Kilit yoksa atış atlanır. Kilit sonrası kamera okunmaz.

[V3 profili](timed-auto.md) korunur. 3 s hazırlık ve 6 s besleme, 12 s park rezervine tabidir. PARK ONLY kamera, atıcı, intake, feeder veya lift başlatmaz. DRIVE_P1 → REAR_TURN → DEPART → DRIVE_P2 → CORNER → PARK kullanır.

[Kurallar G304, G402 ve G417](https://ftc-resources.firstinspires.org/ftc/game/manual-11) kapsamında kurulumda robot kendi yarısında, duvara temas eder, yükleme bölgesi ve FLOWER hacmi dışında kalır. Dört ön yük temasını, başlangıç sınırlarını ve hareketsizliği fiziksel olarak kontrol edin. Rakibi engellemeyin. PARK için kendi yükleme bölgesiyle en az kısmi örtüşme gerekir.

FieldEnvelopeTest her doğru ve pivotta 1001 örnek kullanır. [Kurulum rehberindeki FLOWER konumları](https://ftc-resources.firstinspires.org/ftc/field/eventfieldguide) için duvarlarda yaklaşık 6 × 6 inç kutular, merkezde 49.46 × 38.95 inç çerçeve alınır. Kırmızı park x=0–11, y=96–120, mavi park x=133–144, y=24–48 kabul edilir.

**Modelin sınırları** — Tam 15.5822 × 16 inç dikdörtgen ve ayrıca 14.5822 × 16 inç gövdenin arkasına ortalanmış 3 × 1 inç kamera varsayımı taranır. Dört nominal iz de duvarları ve orta çizgiyi aşmadı, FLOWER ve çerçeveyle çakışmadı, kendi park bölgesine girdi. MIRROR başlangıç FLOWER yan payı 1 inç, P1 dönüşünde orta çizgi payı yaklaşık 1.04 inç, son duvar payı yaklaşık 1.50 inçtir. NORMAL son duvar payı yaklaşık 0.69 inçtir.

**Fiziksel kabul** — Sürüşten önce pivot merkezine göre gerçek ön, arka ve yan sınırlar ile kamera gövdesi, kablolar, lift ve diğer çıkıntılar ölçülmeli. Depoda mutlak ölçüler yok. Kamera için belgelenen 12 cm eski montaja göre değişimdir. Arkaya erişim 7.7911 inçi aşarsa başlangıç duvarla çakışır. 8 inçlik olumsuz örnek testte bunu gösterir. Duvar temasını ve gerçek ölçüleri doğrulamadan çalıştırmayın. Arka engel algılama yok. Boş sahada STOP, iki yönde ayrı ayrı dönüşler, P2, kısa geri sürüş, batarya ve yük etkisi, fren mesafesi, son park örtüşmesi ve diğer robotlarla açıklık kontrol edilmeli.

## SON SON SON TELEOP

Yalnız LEGACY_POWER profilinde gamepad1 D-pad DOWN basılıyken önce feeder kesilir ve intake −0.25 çalışır. LT ve RT birlikte basılsa bile geri komut önceliklidir. Bırakınca tetikler tekrar değerlendirilir. LT yalnız intake, RT hazır olduğunda intake ve feeder, LT+RT birlikte kapalı. Main ve SON SON SON TELEOP atıcıları normal çalışmada %90 açık çevrimde kalır. X/Y lift yukarı/aşağı, A yön sıfırlama, B yön tutma, LB nişan, RB hassas sürüş. Intake kanal ve aşırı akım kilidi, STOP ve Main/Test kontrolleri korunur.

## Geri dönüş

Önce Driver Station'da ITOBOT: TIMED AUTO seçilebilir. Tam geri dönüş için bu çalışma dizinindeki yerel kopyayı doğrulayın ve robot dururken doğru Control Hub'a kurun. APK Git'e eklenmedi.

```sh
sha256sum -c .rollback/SHA256SUMS
adb -s CONTROL_HUB_SERIAL install -r .rollback/TimedAuto-4b9a3c6.apk
```

SHA-256 `8103ec735efe1d9eccfee5234bac511736887a32366c898c338ed48c1f71c91b`. Kaynak için mevcut çalışma ağacını değiştirmeden `git worktree add --detach ../itobot-v3 golden/timed-auto-v3` kullanın. Yeniden derlenen APK'nın özeti farklı olabilir.
