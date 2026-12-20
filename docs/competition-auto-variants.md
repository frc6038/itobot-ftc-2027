# BIOBUZZ otonom seçenekleri

Operatörün fiziksel olarak doğruladığı sürüm `4b9a3c60019730315ee8001c2cba227383fcd184` üzerindeki **ITOBOT: TIMED AUTO**. Bu bilgi eski V3 belgesindeki deneme durumunu günceller. Yeni seçenekler fiziksel kabul bekliyor. Driver Station'da 30 saniye zamanlayıcıyla INIT → START kullanılır. Ek onay yok. STOP ve 29 s sınırı korunur.

## Driver Station

| Atış | Yalnız park | Başlangıç duvarı | Dönüşüm | Yakın küme (yalnız atış) | Durum |
|---|---|---|---|---|---|
| ITOBOT: RED NORMAL | ITOBOT: RED PARK | Seyirci | IDENTITY | RED AUDIENCE 34–37 | Saha testi |
| ITOBOT: BLUE NORMAL | ITOBOT: BLUE PARK | Skor masası | BOTH | BLUE SCORING 42–45 | Saha testi |
| ITOBOT: RED MIRROR | ITOBOT: RED PARK MIRROR | Skor masası | Y | RED SCORING 30–33 | Kilitli |
| ITOBOT: BLUE MIRROR | ITOBOT: BLUE PARK MIRROR | Seyirci | X | BLUE AUDIENCE 38–41 | Kilitli |

Kilitli dört seçenek INIT'te sebebi bildirir. START motor çalıştırmaz. Yükleme bölgesine ulaşan, FLOWER'dan kaçınan farklı bir güzergâh gerekecek. Denenmemiş kestirme eklenmedi.

**Diğer ITOBOT otonomları** — TIMED AUTO, SAFE AUTO ve Auto Competition kırmızı rota kullanır. Auto Preload sabit kırmızı atıştır. Flower Maneuver Test yerel manevra içindir. Competition Path Dry Run kırmızı rota kullanır. Vision Cross Test ve kuru koşudaki küme seçimi geometriyi yansıtmaz. Navigation Path Test, Straight Tick Test ve Motion Sequence Test hareket tanılarıdır. Bu grupta ayrı kayıtlı aynalı saha rotası yoktur. Deneysel seçeneklerin mevcut kilitleri korunur.

## Koordinatlar

[Resmî saha, şekil 9-2, 9-8, 9-12 ve 9-17](https://ftc-resources.firstinspires.org/ftc/game/manual-09) ile depodaki Route, TimedRoute ve docs/HARDWARE.md karşılaştırıldı. Nominal 144 × 144 inç planda orijin kırmızı seyirci köşesi, +X maviye, +Y skor masasına, açı +X'ten saat yönünün tersine. Bu eşleştirme kırmızı başlangıç, P1 atış doğrultusu ve kırmızı park konumuyla tutarlı. V3 mutlak konum ölçmez.

Her satır yukarıdaki iki seçenek için ortaktır. Üçlüler (x, y, yol açısı °). P2 ve PARK geri sürülür. Son üç sütun kesintisiz şasi hedefleridir.

| Dönüşüm | START | P1 | P2 | PARK | Arka dönüş | DEPART / P2 | CORNER / PARK |
|---|---|---|---|---|---:|---:|---:|
| IDENTITY | 58.924, 7.7911, 90 | 58.7151, 29.1077, 90.5613 | 32.6338, 41.4057, 154.755 | 10.9649, 97.3269, 111.1808 | 270.5613 | 334.755 | 291.1808 |
| BOTH | 85.076, 136.2089, 270 | 85.2849, 114.8923, 270.5613 | 111.3662, 102.5943, 334.755 | 133.0351, 46.6731, 291.1808 | 450.5613 | 514.755 | 471.1808 |
| Y | 58.924, 136.2089, −90 | 58.7151, 114.8923, −90.5613 | 32.6338, 102.5943, −154.755 | 10.9649, 46.6731, −111.1808 | −270.5613 | −334.755 | −291.1808 |
| X | 85.076, 7.7911, 90 | 85.2849, 29.1077, 89.4387 | 111.3662, 41.4057, 25.245 | 133.0351, 97.3269, 68.8192 | −90.5613 | −154.755 | −111.1808 |

270.5613° ile −89.4387° aynı yönü gösterir. X için (144−x, y, 180−θ), Y için (x, 144−y, −θ), BOTH için (144−x, 144−y, θ+180). Tek yansımada dönüş işareti tersine döner. İleri ve geri sürüş işaretleri, motor yönleri, gerçek IMU ve kamera ölçümleri korunur.

## Saha ve görüş

[Oyun kitabı 10.3.1, şekil 10-2 ve PARK](https://ftc-resources.firstinspires.org/ftc/game/manual-10) başlangıçta kırmızı seyirci ve mavi skor masası hücrelerinin yukarı baktığını gösterir. V3 sabit RED SCORING bekler. RED NORMAL resmî dizilişi esas alır. Antrenman sahasında farklı diziliş varsa beklenen hücre görünmeyebilir. FTC SDK 12.0.0 AprilTagGameDatabase ve [FIRST küme rehberi](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html) ile eşleme kontrol edildi. VisionPortalVisionIO yalnız doğru ittifakta, tek uygun küme, |roll| < 90° ve en fazla 100 ms yaş koşullarında gözlem verir. AIM ayrıca yakın hücre kimliğini ve V3 açı, mesafe, zaman sınırlarını arar. Kilit yoksa atış atlanır. Kilit sonrası kamera okunmaz.

[V3 profili](timed-auto.md) korunur. 3 s hazırlık ve 6 s besleme, 12 s park rezervine tabidir. PARK ONLY kamera, atıcı, intake, feeder veya lift başlatmaz. DRIVE_P1 → REAR_TURN → DEPART → DRIVE_P2 → CORNER → PARK kullanır.

[Kurallar G304, G402 ve G417](https://ftc-resources.firstinspires.org/ftc/game/manual-11) kapsamında kurulumda robot kendi yarısında, duvara temas eder, yükleme bölgesi ve FLOWER hacmi dışında kalır. Dört ön yük temasını, başlangıç sınırlarını ve hareketsizliği fiziksel olarak kontrol edin. Rakibi engellemeyin. PARK için kendi yükleme bölgesiyle en az kısmi örtüşme gerekir.

FieldEnvelopeTest her doğru ve pivotta 1001 örnek kullanır. Varsayımsal merkezli gövde 15.5822 × 16 inçtir. Uzunluk başlangıç duvar mesafesinin iki katı, genişlik örnek değerdir. Çerçeve için ortada 49.46 × 38.95, FLOWER için duvarlarda yaklaşık 6 × 6 kutular kullanılır. Kırmızı park kutusu x=0–11, y=96–120, mavi karşılığı x=133–144, y=24–48 alınır. Dört iz de bu modelde duvarları, orta çizgiyi ve merkezi çerçeveyi geçmedi. IDENTITY ve BOTH kendi park kutusuyla örtüştü. X ve Y parkı kaçırdı ve FLOWER kutusuyla kesişti.

**Fiziksel kabul** — Gerçek dış sınırları ve dönme merkezini ölçün. Kamera ve çıkıntıları, bantları, saha toleransını, diğer robotları, fren kaymasını ve batarya etkisini kontrol edin. Arka engel algılama yok. Boş sahada önce PARK ve STOP, sonra normal rotalarda doğru küme, roll, atış menzili, dört ön yükün çıkışı ve son park örtüşmesini kaydedin. Zamanlı sürüşte nominal park merkezinin yan duvara uzaklığı 10.9649 inçtir. Örnek gövdeyle bile son duvar payı yaklaşık 0.7 inçtir. Simülasyon güvenlik veya puan garantisi vermez.

## Geri dönüş

Önce Driver Station'da ITOBOT: TIMED AUTO seçilebilir. Tam geri dönüş için bu çalışma dizinindeki yerel kopyayı doğrulayın ve robot dururken doğru Control Hub'a kurun. APK Git'e eklenmedi.

```sh
sha256sum -c .rollback/SHA256SUMS
adb -s CONTROL_HUB_SERIAL install -r .rollback/TimedAuto-4b9a3c6.apk
```

SHA-256 `8103ec735efe1d9eccfee5234bac511736887a32366c898c338ed48c1f71c91b`. Kaynak için mevcut çalışma ağacını değiştirmeden `git worktree add --detach ../itobot-v3 golden/timed-auto-v3` kullanın. Yeniden derlenen APK'nın özeti farklı olabilir.
