# BIOBUZZ otonom seçenekleri

Ana yarışma rotası **DIRECT SHOOT**. Operatörün fiziksel kabulü `golden/direct-shoot-v1` etiketindeki RED DIRECT SHOOT için geçerlidir (`9823aa1a96a17679c8efcc97e5c11b3d01912de2`). RED NORMAL son PARK fazına kadar aynı komut izini kullanır. Yeni APK ve dönüştürülmüş rotalar sahada doğrulanmalıdır. Driver Station'da 30 saniye zamanlayıcıyla INIT → START kullanılır. Ek onay yok.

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

Yedek rota P2’ye kadar IDENTITY satırını izler ve (10.9649, 97.3269) inçte biter. P1'de REAR_TURN yoktur. Nominal toplam üst sınır 21800 ms, döngü ve yazım gecikmeleri hariç. Gerçek atış mesafesi P1'den daha uzundur. Dönüştürülmüş rotalarda isabet, geri sürüş süresi ve park ayrıca ölçülmeli.

[Başlangıç kuralı G304](https://ftc-resources.firstinspires.org/ftc/game/manual-11) için duvar teması ve dört ön yük dahil gerçek yerleşimi kontrol edin. Modelde ön erişim 7.7911 inç olduğunda duvara temas var. Ön erişim 8 inç ise aynı pivotta taşma olur. Gerçek gövde, ön çıkıntılar ve arka kamera ölçülmeden yerleşim doğrulanamaz.

## Driver Station

**Competition** grubunun tamamında şasi önü belirtilen duvara temas eder. Pivot inç cinsindendir. Atışlı seçeneklerde arka atıcıyı belirtilen hücreye fiziksel olarak doğrultun. Kamera, AprilTag, AIM ve ilk 180° dönüş yoktur. Üç doğru da geri sürülür.

| Seçim | Ön duvar | Pivot (x, y) | Şasi | START sonrası |
|---|---|---|---:|---|
| ITOBOT: RED NORMAL | Seyirci | 58.924, 7.7911 | 270° | RED AUDIENCE atışı ve park |
| ITOBOT: BLUE NORMAL | Skor masası | 85.076, 136.2089 | 90° | BLUE SCORING atışı ve park |
| ITOBOT: RED MIRROR | Skor masası | 59.5, 136.2089 | 90° | Yalnız park |
| ITOBOT: BLUE MIRROR | Seyirci | 84.5, 7.7911 | 270° | Yalnız park |
| ITOBOT: RED PARK | Seyirci | 58.924, 7.7911 | 270° | Yalnız park |
| ITOBOT: BLUE PARK | Skor masası | 85.076, 136.2089 | 90° | Yalnız park |
| ITOBOT: RED PARK MIRROR | Skor masası | 59.5, 136.2089 | 90° | Yalnız park |
| ITOBOT: BLUE PARK MIRROR | Seyirci | 84.5, 7.7911 | 270° | Yalnız park |

Standart HIVE başlangıcında MIRROR tarafında erişilebilir etkin hücre garanti edilmez. MIRROR daima PARK MIRROR ile aynı rotayı çalıştırır. Competition MIRROR ve PARK MIRROR 8000 ms, SIDE PARK 15000 ms bekler. Hepsinde atıcı, feeder ve intake kapalıdır. Normal PARK gecikmesiz başlar.

**Field Test** grubundaki ITOBOT: RED DIRECT SHOOT yedeği RED NORMAL ile aynı yerleşimi kullanır. **Legacy Vision** grubunda sekiz eski adın ITOBOT: sonrasına LEGACY eklenmiştir (örneğin ITOBOT: LEGACY RED NORMAL). Bu eski seçeneklerde şasi arkası başlangıç duvarına bakar, P1 ileri sürülür ve REAR_TURN yapılır. Eski MIRROR koşullu kamera atışını korur. Bu yerleşimi Competition grubunda kullanmayın.

**Diğer ITOBOT otonomları** — TIMED AUTO, SAFE AUTO ve Auto Competition kırmızı rota kullanır. Auto Preload sabit kırmızı atıştır. Flower Maneuver Test yerel manevra içindir. Competition Path Dry Run kırmızı rota kullanır. Vision Cross Test ve kuru koşudaki küme seçimi geometriyi yansıtmaz. Navigation Path Test, Straight Tick Test ve Motion Sequence Test hareket tanılarıdır. Bu grupta ayrı kayıtlı aynalı saha rotası yoktur. Deneysel seçeneklerin mevcut kilitleri korunur.

## Koordinatlar

[Resmî saha, şekil 9-2, 9-8, 9-12 ve 9-17](https://ftc-resources.firstinspires.org/ftc/game/manual-09) ile depodaki Route, TimedRoute ve docs/HARDWARE.md karşılaştırıldı. Nominal 144 × 144 inç planda orijin kırmızı seyirci köşesi, +X maviye, +Y skor masasına, açı +X'ten saat yönünün tersine. Bu eşleştirme kırmızı başlangıç, P1 atış doğrultusu ve kırmızı park konumuyla tutarlı. V3 mutlak konum ölçmez.

NORMAL ve PARK aynı izi izler. Son iki satır yalnız Legacy Vision MIRROR geometrisini gösterir. Üçlüler (x, y, hareket doğrultusu °). Başlangıç şasi açısı yukarıdaki seçim tablosundadır. Son üç sütun kesintisiz şasi hedefleridir.

| Dönüşüm | START | P1 | P2 | PARK | P1 şasi | DEPART / P2 | CORNER / PARK |
|---|---|---|---|---|---:|---:|---:|
| IDENTITY | 58.924, 7.7911, 90 | 58.7151, 29.1077, 90.5613 | 32.6338, 41.4057, 154.755 | 13.0335, 91.9884, 111.1808 | 270.5613 | 334.755 | 291.1808 |
| BOTH | 85.076, 136.2089, 270 | 85.2849, 114.8923, 270.5613 | 111.3662, 102.5943, 334.755 | 130.9665, 52.0116, 291.1808 | 450.5613 | 514.755 | 471.1808 |
| RED PARK MIRROR | 60, 136.2089, −90 | 59.7911, 114.8923, −90.5613 | 32.6338, 102.5943, −155.636926 | 10.9649, 97.3269, −166.337215 | −270.5613 | −335.636926 | −346.337215 |
| BLUE PARK MIRROR | 84, 7.7911, 90 | 84.2089, 29.1077, 89.4387 | 111.3662, 41.4057, 24.363074 | 133.0351, 46.6731, 13.662785 | −90.5613 | −155.636926 | −166.337215 |

270.5613° ile −89.4387° aynı yönü gösterir. X için (144−x, y, 180−θ), Y için (x, 144−y, −θ), BOTH için (144−x, 144−y, θ+180). NORMAL dönüşümleri ve V3 hareket profili korunur.

### Competition MIRROR ve PARK MIRROR

START ile 8000 ms MIRROR WAIT geri sayımı başlar. 29 s sınırı aynı START anından ölçülür. Driver Station’da Competition grubunu, tam adı ve Source değerini kontrol edin. FIRST/itobot-auto kayıtları başlangıç, bekleme sonu ve ilk sıfır dışı sürüş komutunu monoton nanosaniye cinsinden içerir.

| Nokta | RED (inç) | BLUE (inç) | RED / BLUE geri sürüş şasi açısı | Hareket + fren (ms) |
|---|---|---|---|---|
| START | 59.5, 136.2089 | 84.5, 7.7911 | 90° / 270° | 8000 bekleme |
| P1 | 58.924, 124.1373 | 85.076, 19.8627 | 87.2682° / 267.2682° | 800 + 450 |
| P2 | 39.8268, 122.0106 | 104.1732, 21.9894 | 6.3544° / 186.3544° | 1080 + 450 |
| P3 | 13.9218, 131.021 | 130.0782, 12.979 | −19.1789° / 160.8211° | 1420 + 450 |
| P4 | 10.0391, 100.7003 | 133.9609, 43.2997 | 82.7027° / 262.7027° | 1380 + 450 |

141.5 inç başlangıç Y değeri gövdeyi 5.2911 inç duvarın dışına taşır. Y düzeltmesinden sonra X=58.7151 ile FLOWER kutusuna hâlâ 0.2849 inç taşma olur. X=59.5 ile başlangıç yan payı 0.5 inçtir. Duvarı dik terk etmek için ilk 180 ms şasi başlangıç açısını tutar. P1/P2/P3 dönüşleri en çok 4200/2600/4900 ms sürer ve her birinde 300 ms fren uygulanır. V3 güçlerine göre 305 ms rampa ve yavaşlama kaybı çıkarılarak nominal mesafeler ölçeklenmiştir. Frenlerle hareket üst sınırı 19080 ms, beklemeyle toplam 27080 ms. Donanım ve döngü gecikmeleri hariçtir. P4 duvar payı yaklaşık 1.114 inçtir. Fiziksel kabul bekleniyor.

### Competition SIDE PARK

RED (9.8428, 130.0129) → (10.0517, 116.6184) → (10.3781, 87.5493). BLUE aynı izin 180° dönüşüdür. 15000 ms bekleme ardından FL/FR/RL ve IMU ile tek geri profil, 0.60 güç sınırı ve P1’de yalnız küçük yön düzeltmesi uygulanır. Başlangıç 90° / 270°. Gövde yan payı nominal en az 1.72 inç. Verilen START duvara temas etmiyor. P2’de gövde yükleme bölgesini geçmiş oluyor. Bu yerleşim ve park puanı için saha kabulü yoktur.

### Legacy Vision MIRROR yerleşimi ve süre tahmini

Önerilen x=58.924 ve x=85.076 başlangıçlarında 16 inç genişlik varsayımıyla FLOWER kutusuna 0.076 inç taşma var. START ve P1 aynı yönde 1.076 inç merkeze kaydırıldı. İlk doğru, başlık ve güç profili korundu. P2 önerildiği gibi kaldı. Parkı ittifak belirler. P2 ve PARK için şasi açısı atan2(−Δy, −Δx) ile bulunur ve önceki kesintisiz açıya en yakın değer seçilir. Çıkış −65.075626°, köşe −10.700289° olur. İkisi de saat yönündedir. Çıkış ve köşe freninden sonra 5° üstü hata sürüşü keser. V3'ün 18° eşiği bu küçük köşenin tamamen kaçırılmasını yakalamaz.

| Faz | Güç | Hareket üst sınırı (ms) | Fren (ms) |
|---|---:|---:|---:|
| DRIVE_P1 | −0.64 | 1170 | 450 |
| DEPART | −0.60 | 3100 | 300 |
| DRIVE_P2 | −0.63 | 1520 | 450 |
| CORNER | −0.60 | 2700 | 300 |
| PARK | −0.60 | 1080 | 450 |

[V3 ölçüm kaydı A](timed-auto.md) geri sürüşlerde 1393 ms / 987.5 tik ve 2244 ms / 2054.75 tik veriyor. 387.75 tik / 0.265 m ile 0.757227 m ve 0.566418 m hedefleri yaklaşık 1108 ve 829 tiktir. 460 ms doğrusal kalkış ile son 300 ms yarı güce iniş tam güç eşdeğerinden 230 + 75 = 305 ms götürür. Aynı rampayı varsayarak ilk tahmin 305 + (ölçülen ms − 305) × hedef tik / ölçülen tik olur. Yaklaşık 1526 ve 1087 ms sonuçları 20 ms adımına yuvarlandı. V3 nominal mesafe ve süre oranları aynı yöntemle 1520 ve 1084 ms veriyor. Gerçek fren kayması, batarya, yük ve geçmiş güç farkı ölçülmeli. Bu süreler fiziksel kalibrasyon bekliyor.

MIRROR için frenler dahil nominal üst sınır 11520 ms. Döngü ve donanım gecikmeleri bu tahmine dahil değildir.

## Saha kontrolü

[Kurallar G304, G402 ve G417](https://ftc-resources.firstinspires.org/ftc/game/manual-11) kapsamında kurulumda robot kendi yarısında, duvara temas eder, yükleme bölgesi ve FLOWER hacmi dışında kalır. Dört ön yük temasını, başlangıç sınırlarını ve hareketsizliği fiziksel olarak kontrol edin. Rakibi engellemeyin. PARK için kendi yükleme bölgesiyle en az kısmi örtüşme gerekir.

FieldEnvelopeTest her doğru ve pivotta 1001 örnek kullanır. [Kurulum rehberindeki FLOWER konumları](https://ftc-resources.firstinspires.org/ftc/field/eventfieldguide) için duvarlarda yaklaşık 6 × 6 inç kutular, merkezde 49.46 × 38.95 inç çerçeve alınır. Kırmızı park x=0–11, y=96–120, mavi park x=133–144, y=24–48 kabul edilir.

**Modelin sınırları** — Tam 15.5822 × 16 inç dikdörtgen ve ayrıca 14.5822 × 16 inç gövdenin arkasına ortalanmış 3 × 1 inç kamera varsayımı taranır. Dört nominal iz de duvarları ve orta çizgiyi aşmadı, FLOWER ve çerçeveyle çakışmadı, kendi park bölgesine girdi. Legacy MIRROR başlangıç FLOWER yan payı 1 inç, P1 dönüşünde orta çizgi payı yaklaşık 1.04 inç, son duvar payı yaklaşık 1.50 inçtir. Yalnız Competition grubundaki RED NORMAL, BLUE NORMAL, RED PARK ve BLUE PARK için son geri sürüş 2200 ms, azami güç 0.60 ve fren 450 ms. Rampa ve yavaşlama hesaba katıldığında P2’den itibaren mesafe (2200 − 305) / (2400 − 305) oranında değişir. Nominal mesafe 59.97 inçten 54.25 inçe düşer, tam dikdörtgenin son duvar payı 0.69 inçten 2.76 inçe çıkar.

**Park puanı riski** — Pivot artık bölge dışında. Kamera hariç gövdenin arka kenar orta noktası kırmızıda (10.580, 98.321), mavide (133.420, 45.679) inç ile içeride kalır. Kısmi örtüşme azalır. Kısa sürüş veya yön hatası park puanını kaybettirebilir. Gerçek duvar açıklığı ve park kabulü saha testi bekliyor.

**Fiziksel kabul** — Sürüşten önce pivot merkezine göre gerçek ön, arka ve yan sınırlar ile kamera gövdesi, kablolar, lift ve diğer çıkıntılar ölçülmeli. Depoda mutlak ölçüler yok. Kamera için belgelenen 12 cm eski montaja göre değişimdir. Öne erişim 7.7911 inçi aşarsa başlangıç duvarla çakışır. 8 inçlik olumsuz örnek testte bunu gösterir. Duvar temasını ve gerçek ölçüleri doğrulamadan çalıştırmayın. Arka engel algılama yok. Boş sahada STOP, iki yönde ayrı ayrı dönüşler, P2, kısa geri sürüş, batarya ve yük etkisi, fren mesafesi, son park örtüşmesi ve diğer robotlarla açıklık kontrol edilmeli.

## SON SON SON TELEOP

Yalnız LEGACY_POWER profilinde gamepad1 D-pad DOWN basılıyken önce feeder kesilir ve intake −0.25 çalışır. LT ve RT birlikte basılsa bile geri komut önceliklidir. Bırakınca tetikler tekrar değerlendirilir. LT yalnız intake, RT hazır olduğunda intake ve feeder, LT+RT birlikte kapalı. Main ve SON SON SON TELEOP atıcıları normal çalışmada %95 açık çevrimde kalır. X/Y lift yukarı/aşağı, A yön sıfırlama, B yön tutma, LB nişan, RB hassas sürüş. Intake kanal ve aşırı akım kilidi, STOP ve Main/Test kontrolleri korunur.

## Geri dönüş

Öncelikli yedek ITOBOT: RED DIRECT SHOOT. Kabul edilen debug APK için `sha256sum -c .rollback/DirectShoot-9823aa1.sha256` çalıştırın. `.rollback/DirectShoot-9823aa1.apk` SHA-256 değeri `4185c87e2072a1bfed5798a7f028489ce46eb9e238795541cdc2d546161162f3`. Bu APK eski TeleOp %90 ayarını da geri getirir.

Daha eski seçenek ITOBOT: TIMED AUTO (`golden/timed-auto-v3`, `4b9a3c60019730315ee8001c2cba227383fcd184`). Tam geri dönüş için bu çalışma dizinindeki yerel kopyayı doğrulayın ve robot dururken doğru Control Hub'a kurun. APK Git'e eklenmedi.

```sh
sha256sum -c .rollback/SHA256SUMS
adb -s CONTROL_HUB_SERIAL install -r .rollback/TimedAuto-4b9a3c6.apk
```

SHA-256 `8103ec735efe1d9eccfee5234bac511736887a32366c898c338ed48c1f71c91b`. Kaynak için mevcut çalışma ağacını değiştirmeden `git worktree add --detach ../itobot-v3 golden/timed-auto-v3` kullanın. Yeniden derlenen APK'nın özeti farklı olabilir.
