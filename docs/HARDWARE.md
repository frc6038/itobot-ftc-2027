# Hardware and calibration

## TeleOp horizontal aim (first version)

- Configure an upright USB webcam named `Webcam 1`, pointing in the launch direction.
- With INIT active, use gamepad 1 D-pad left for RED or right for BLUE, before START.
  No alliance is selected by default; aim cannot turn until an alliance is selected.
- Hold LB to replace only rotation with camera bearing correction. Translation stays manual
  and robot-centric. Release LB or move the right stick horizontally to resume manual turning.
- Only the selected alliance's SCORING/AUDIENCE clusters with finite roll inside (-90, 90)
  are eligible. This follows FIRST's upright-camera scoring-cell heuristic; it is not proof
  of an unobstructed shot. Two eligible clusters on the same HIVE invalidate the frame. The initial version has no automatic search or autonomous translation.
- Missing/stale targets command zero automatic turn. The 100 ms limit uses the original
  frame acquisition time, not the time the result was read. A missing camera leaves manual
  driving available; the Driver Station reports the initialization error.
- Initial gain 2.5/radian, minimum turn 0.22, maximum turn 0.60, tolerance 2.5 degrees. Adjust
  `RobotConfig.Vision` after checking bearing sign and camera/shooter alignment on the robot.
  TeleOp retains its provisional zero offset. Autonomous requires a separate measured offset.
- Main RT alone requests manual feed with both calibrated shooter speeds ready and no hardware fault. Camera and alliance selection are optional in manual mode.
- LB alone only steers. LB + RT additionally requires approved vision settings, a fresh stable CELL in range, neutral drive, still wheels and settled yaw. Turning with the stick blocks assisted feed while LB is held. Release RT first to stop feeding. Releasing LB first selects manual feed if RT remains held.

References: [FIRST AprilTag cluster targeting](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-apriltag-clusters/tech-tip-apriltag-clusters.html),
[BIOBUZZ season materials](https://ftc-resources.firstinspires.org/ftc/game).

Hardware names and provisional defaults are in `RobotConfig`. Configure matching names in the Robot Controller: `frontLeft`, `frontRight`, `rearLeft`, `rearRight`, `imu`, and `Webcam 1`; the two optional ToF names are `frontLeftTof` and `frontRightTof`.

Before first drivetrain operation:

1. Put the robot on blocks and run **ITOBOT Diag: Drive Motor Direction**. Confirm and, if needed, change only the four motor directions in `RobotConfig.Drive`.
2. Run **Drive Bring-Up** at its capped power and verify forward, strafe, and rotation.
3. Set the actual Control Hub logo/USB orientation in `RobotConfig.Imu`, then validate positive CCW heading in **IMU**.
4. Only for optional OTOS diagnostics, measure OTOS center offset, calibrate angular then linear scalar, and put values in `RobotConfig.Otos`. Check the result with **OTOS**.
5. Set the camera position in its FTC configuration; use **Vision** to validate target range/bearing/yaw. Vision does not localize from BIOBUZZ tags.
6. Measure conservative stop/slowdown distances if ToF sensors are installed before enabling `CollisionGuard` in a competition subsystem.

Motor model, gear ratio, wheel diameter, OTOS offset/scalars, hub orientation, camera mounting, ToF presence, and control tuning are intentionally calibration items, not assumptions in core logic.

## Dual-hub motor mapping

| Module | Motor port | Hardware name |
|---|---:|---|
| Control Hub | 0 | rearLeft |
| Control Hub | 1 | frontLeft |
| Control Hub | 2 | frontRight |
| Control Hub | 3 | rearRight |
| Expansion Hub | 0 | intake |
| Expansion Hub | 1 | shooterLeft |
| Expansion Hub | 2 | shooterRight |
| Expansion Hub | 3 | feeder |

Connect the Expansion Hub using RS485 and XT30 power
with the robot powered off.

Drive uses RUN_WITHOUT_ENCODER. Position reads remain available if wired. Left drive motors use FORWARD and right motors REVERSE.

## Intake mechanism

- Hardware name: intake
- Run mode: RUN_WITHOUT_ENCODER
- Initial direction: FORWARD (requires physical validation)
- Intake power 1.0, outtake magnitude 0.25
- Gamepad 1 LT: intake
- Gamepad 1 RT requests intake and, in Main only, manual feed or assisted feed with LB
- Both triggers or neither: stop
- Diagnostic: ITOBOT Diag: Intake
- Configuration: RobotConfig.Intake

Disable RobotConfig.Intake.ENABLED for drivetrain-only
operation when the intake hardware is not installed.

Validate motor direction and mechanical clearance before
increasing the configured power.

## Dual positional lift

In Driver Station Robot Configuration choose the standard positional **Servo**
type for both devices. Remove the previous continuous rotation entries, save
and activate. Compare the SDK controller connections in telemetry to the table.

| Hub | Servo port | Name | SDK direction |
|---|---|---|---|
| Control Hub | 0 | `flowerLiftLeft` | FORWARD |
| Expansion Hub | 0 | `flowerLiftRight` | REVERSE |

### Direct lift controls in Main and Test TeleOp

Both profiles use the same 500–2500 µs mapping and direct paired commands.
Release gamepad 1 X and Y if held at START.
X commands both servos directly to `TEST_UP=1.0` (nominal 180°), Y to
`TEST_DOWN=0.0` (nominal 0°). Both or neither retain the last target.
The SDK reverses the right output. INIT and START send no position.
Holding PWM may exert torque. A fault may disable PWM and release a load.

The operator confirmed both endpoints and full travel in both directions with
the linkages installed under competition load. Main TeleOp requires
`COMPETITION_ENABLED=true`, `ASSEMBLED_TRAVEL_VERIFIED=true` and
`DISCONNECTED_BENCH_TEST=false`. These settings apply to the tested assembly.
Clear travel verification and recheck after changing the linkage, load,
directions or endpoints. Disconnected bench mode enables only the Test TeleOp
lift among the two driving profiles. Shooter and feeder stay disabled in Test
TeleOp. Main starts validated velocity targets at START. Both feed modes require RT and both speeds. LB + RT also requires target lock.

### Unloaded calibration

1. Disconnect both mechanical linkages and support the mechanism independently.
   Check both labels and order variants against the exact data sheet. Confirm
   positional DS3230 180° operation, 500–2500 µs travel, 1500 µs center and
   a suitable supply for both servos including stall current. A [180° product
   listing](https://evelta.com/ds3230-6v-30kg-cm-180deg-1-397-rc-digital-servo-motor-waterproof-ip66/)
   cannot identify the units mounted on the robot. Leave the mode locked if uncertain.
2. In INIT release A and B, then press both to confirm the above checks for this
   session. Release the controls and press START. INIT and START issue no position
   command. With no confirmation, restart INIT to unlock. The first L3 command
   on each side sets and checks its PWM range, then requests 90°. This can move
   the shaft immediately. SDK scaling is 0–1. Direction is applied once by the SDK.
3. RB cycles LEFT, RIGHT, BOTH. Start each individual side with L3. Hold X/Y
   to increase/decrease the command at 30 degrees/s or 5 degrees/s with LB.
   Each D-pad press adds/subtracts 5° (up/down) or 1° (right/left). Release
   or hold both X and Y to retain the target. Commands clamp to 0–180°.
4. Verify each physical direction before recording. Change LEFT_REVERSED or
   RIGHT_REVERSED in RobotConfig.Lift if necessary and start a new session.
   With adjustment buttons released, wait for the shaft to settle. A records
   UP and B records DOWN for the selected individual servo. Use distinct
   values per side. R3 toggles normalized values alongside the angles. Copy
   all four values before STOP. Records live in RAM only.
5. End each individual calibration at the same named endpoint, e.g. DOWN.
   BOTH requires all four confirmations. Positive changes advance toward UP,
   negative toward DOWN. The longer arc sets the step, and both commands use
   DOWN + progress × (UP − DOWN). L3 explicitly centers both at 90°.
   If the centers have different normalized progress, individually return to
   matching endpoints and record them again before paired adjustment.
   Keep both linkages disconnected throughout this test.

Telemetry reports logical angle, normalized command, nominal pulse after SDK
direction reversal and PWM status. There is no shaft feedback. STOP sends no
new position. Retained PWM can exert holding torque. A detected output fault
blocks further commands and attempts to disable both PWM outputs. Disabling
PWM can release a load. Never transfer unloaded endpoints to an assembled
mechanism without verifying its clearance, travel and load retention.

## Competition acceptance

**ITOBOT-COMPETITION-004 — Fiziksel kabul sırası.** Başlangıçta yalnız bağlı liftin mevcut hareket onayı korunur. Atıcı hedefleri, atış menzili, enkoder dönüşümleri, rota ve süreler ölçülmemiştir. Her satıra tarih, operatör, commit, robot revizyonu, Hub firmware, batarya, ölçüm, gözlenen sapma ve karar yazın. Değişen donanım ve ayarların onaylarını geri alın. Alanı boşaltın, ilk denemelerde robotu sabitleyin, yüklü denemelerde güvenli bir atış alanı kullanın. Her adımda STOP deneyin. Kablo veya mekanizma müdahalesinden önce enerjiyi kesin.

### 1. Kablolama ve mevcut işlevler

- [ ] Yukarıdaki portları ve her motorun kendi enkoderini kontrol edin. Kontrolcü tek REV Control Hub ve bir Expansion Hub olmalıdır. Expansion motor yönleri 0–3 sırasıyla FORWARD, FORWARD, REVERSE, REVERSE. Lift sol Control 0 FORWARD, sağ Expansion 0 REVERSE. SDK isimlerini fiziksel Hub ile ayrı ayrı doğrulayın.
- [ ] DS3230 modelinin gerçek varyantı için [R502 ve R505](https://ftc-resources.firstinspires.org/ftc/game/manual-12) belgelerini kontrol edin. Konum servosu için 6 V değerlerinde en fazla 8 W mekanik çıkış ve 4 A kilitlenme akımı sınırlarını, besleme uyumunu ve iki servonun eşzamanlı yükünü inceleyin. Yazılımdaki hareket onayı ürünün kurala uygunluğunu kanıtlamaz.
- [ ] **ITOBOT: Test TeleOp** ile X/Y, basılı START, iki tuş birlikte, LT/RT ve çift tetik davranışını kontrol edin. Shooter ve feeder sıfırda kalmalı. Lift INIT ve START sırasında hareket etmemeli. STOP yeni servo konumu istemez. PWM torku kalabilir. Tek taraf PWM hatasında yük düşebilir. Yeniden kalibrasyon gerekirse yalnız bağlantı kolları sökülmüşken yukarıdaki **Lift Position Test** sırasını uygulayın.
- [ ] **ITOBOT Diag: Intake** içinde RT ileri, LT geri, ikisini bırakmak duruş, üst sınır %25. Bu tanılama ile TeleOp tetiklerinin işlevleri farklıdır.

### 2. Sürüş, enkoder ve IMU

- [ ] Şasi sehpada. **ITOBOT Diag: Drive Motor Direction** içinde A/B/X/Y sırasıyla FL/FR/RL/RR, basılıyken %15. Ardından **ITOBOT: Drive Encoder Diagnostic** açın. Tüm tuşları bırakıp LB+RB ile X/Y/A/B kullanın. Bu kez sıralama FL/FR/RL/RR. Tek seçim, %15 güç, en fazla 700 ms. Seçilen teker doğru yönde dönmeli, yalnız kendi SDK sayacı pozitif artmalı. İkinci seçim, bırakma veya süre sınırı hareketi kesmeli.
- [ ] **ITOBOT Diag: IMU** içinde A sıfırlar. Fiziksel logo ve USB yönünü ayarlayın. Saat yönünün tersine pozitif yaw, ±180° geçişi ve dururken sapmayı kaydedin. **ITOBOT Diag: Drive Bring-Up** sol çubukla ileri/yan, sağ X ile dönüş, en fazla %25. B ile yön tutmayı Test TeleOp içinde kontrol edin. Pozitif yaw sapmasını saat yönünde düzeltmeli.
- [ ] Zeminde iki yönde ölçülü ileri ve sağ hareketler için başlangıç ve bitiş tick değerlerini kaydedin. Motor devri başına sayım, toplam redüksiyon ve yüklü çap ile teorik çevre/sayım oranını karşılaştırın. Boşta dönen tekerle mesafe kalibre etmeyin. SDK yönü zaten uygulanmıştır. RUN_WITHOUT_ENCODER sürüş gücü seçimi, pozisyon okunmasına engel olmaz.

| Büyüklük | Hesap |
|---|---|
| İleri tick | (ΔFL + ΔFR + ΔRL + ΔRR) / 4 |
| Sağa tick | (ΔFL − ΔFR − ΔRL + ΔRR) / 4 |
| forwardMetersPerTick | İşaretli ileri mesafe (m) / ileri tick |
| lateralMetersPerTick | İşaretli sağ mesafe (m) / sağa tick |
| maxTicksPerSecond | Ölçülen en yüksek mutlak teker hızı ve örnekleme payı |

- [ ] Değerleri `auto/Calibration.java` içine girip yeniden derleyin. İleri-geri, yan dönüş, kare, çapraz ve yerinde dönüşte bağımsız ölçümle kontrol edin. Teşhiste ilk yön 90°. +X sağ, +Y RED başlangıç duvarından ileri, yaw +X ekseninden saat yönünün tersine radyan. Köprü Pedro'ya inç ve inç/s verir. Yer kayması enkoderle tek başına tespit edilemez.
- [ ] İsteğe bağlı ön sensörler için ayrı engel deneyi yapın. Ancak gerçek eşikler kaydedilince `Safety.FRONT_TOF_VERIFIED` açılabilir. TeleOp'ta en yakın geçerli okuma ileri bileşeni sınırlar. İki okuma da geçersizse uyarı verir ve sürücünün komutunu korur. Otonom ileri harekette sınırlama veya iki okumanın kaybı görevi durdurur. Arka ve yan koruma yoktur.

### 3. Atıcı referansı ve sürdürülebilir hedef

- [ ] Mekanizmayı boşaltın. Tam şarjlı paketle **ITOBOT: Shooter RPM Tuning** başlatın. Intake ve feeder kapalı kalır. START sonrasında iki tampon ve tüm seçim tuşlarını bırakın. LB+RB+X ile sol motoru %15 güçte 500 ms deneyin. İkisi de durunca tümünü bırakıp LB+RB+X ile sağ motoru deneyin. Dönüş yönünü gözle kontrol edin. Aktif kanalda pozitif hız ve artan pozisyon, boşta kalan kanalda sıfır hareket beklenir. Çapraz bağlantıyı düzeltmeden devam etmeyin.
- [ ] LB+RB+A basılıyken mevcut 0,95 güçle açık çevrim referansı alın. Başlangıç, minimum ve çalışma voltajlarını, motor tipi, yön, PIDF, iki ayrı ortalama, tepe ve tepe-tepe farkını kaydedin. 1,5 s hızlanma sonrasında en az 1,5 s ve 10 örneklik pencere gerekir. İki kanalda da tepe-tepe farkı minimum hızın %6'sını geçmemeli. Farklı dolu paketlerde tekrarlayın. B, tuş bırakma, çelişkili seçim veya 10 s sona erdirir. Arıza kilitlenirse sorunu giderip yeniden INIT yapın.
- [ ] Birim tick/s. C motor devri başına sayım, G motor devri / çıkış devri, R çıkış devri / atış tekeri devri olsun. Etkin sayım N = C × G × R. Sayım zaten redüktör çıkışına aitse G'yi tekrar çarpmayın. RPM = 60 × tick/s / N. Ters dönüşüm tick/s = RPM × N / 60. Sol ve sağ için doğrulanmış N varsa `LEFT_TICKS_PER_FLYWHEEL_REV` ve `RIGHT_TICKS_PER_FLYWHEEL_REV` alanlarını girin. Aksi halde RPM ekranındaki NaN beklenir.
- [ ] `Shooter.VALIDATED=false` kalırken ölçülen adayları `LEFT_TPS` ve `RIGHT_TPS` olarak girin. Yeniden derleyin, iki X testinden sonra LB+RB+Y deneyin. REV Hub iki ayrı RUN_USING_ENCODER döngüsünü sürdürür. SDK tek argümanlı setVelocity komutunu tam tick/s değerine yuvarlar. Varsayılan PIDF dizileri null. Okunan denetleyici yerel PIDF değilse veya geri besleme katsayıları geçersizse denemeyi reddedin. Gerekirse yalnız ölçümlere dayalı katsayıları tek motor ve tek katsayı değiştirerek sınayın.
- [ ] Dolu ve düşük çalışma şarjında sürekli hız hatası, yükselme süresi, tepe aşımı ve voltaj düşümünü karşılaştırın. Yükte de tutulan iki hedef seçin. Voltaj düşünce azami tork ve hız düşebilir. Doyumda PIDF sabit RPM sağlayamaz. Nominal kabul her iki motorda 200 ms boyunca ±%3, hazır durumdan çıkış ±%5 dışında, geri dönüşte yeniden 200 ms. 500 ms geri bildirim kaybı, ters hareket, %15 üzeri aşım, 4 s izleme hatası veya hız modu kaybı arızayı kilitler. STOP iki hız hedefini ve güçleri sıfırlar.

### 4. Görüş ve ilk yüklü atış

- [ ] **ITOBOT Diag: Vision** içinde START sonrası D-pad sol RED veya sağ BLUE. Ham ilk algı ile Eligible CELL alanını ayırın. SDK 12 kümeleri RED SCORING 30–33, RED AUDIENCE 34–37, BLUE AUDIENCE 38–41 ve BLUE SCORING 42–45. Kamera dik ve atış ekseninde olmalı. Roll mutlak değeri 90° altı bir yön kestirimidir. Devrilen HIVE, ters CELL, örtülme, yanlış ittifak, iki uygun küme ve görüntü kesintisini deneyin.
- [ ] **Main manuel** için önce sistemi boşaltın ve güvenli bir atış alanı seçin. Ölçülen iki sürdürülebilir hız hedefini kontrollü test derlemesinde `Shooter.VALIDATED` ile onaylayın. START ile iki atıcı çalışır. Kamera ve ittifak olmadan RT'yi deneyin. Besleyici yalnız iki motor hazırken çalışmalı. RT bırakıldığında, LT ile birlikte basıldığında, hız düştüğünde veya donanım hatasında kesilmeli. Hız toparlanınca yalnız RT hâlâ basılıysa besleme yeniden başlayabilir. Feeder kanalının devre dışı kalması veya mod kaybı atıcıları da durdurur. Hatanın nedenini giderip yeniden INIT yapın.
- [ ] **Main görüş desteği** için `Vision.MIN_RANGE_METERS`, `MAX_RANGE_METERS`, `AIM_BEARING_OFFSET_RADIANS` ve `TELEOP_FEED_VERIFIED` ayrı onay gerektirir. INIT sırasında ittifak seçin. LB tek başına beslememeli. LB + RT ile doğru CELL, menzil, yatay açı ve duruşu doğrulayın. Kare 100 ms'den eskiyse, hedef kaybolursa, sağ çubukla dönüşü devralırsanız veya robot hareket ederse besleme kesilmeli. Yeniden kilit için en az 150 ms'ye yayılmış üç farklı kare gerekir. **Önce RT'yi bırakın.** RT basılıyken LB'yi bırakmak manuel besleme ister. Kontrollü yükte menzili, dağılımı, tek parça besleme süresini ve hız toparlanmasını ölçün. Başarısız onayı geri alın.
- [ ] **ITOBOT: Auto Preload** için RED tarafında elle hizalayın. `aimOffsetRad`, `minRangeMeters`, `maxRangeMeters`, `pulseMs` (tek indeks), `gapMs` (asgari mekanik ara) ve `aimVerified` ayrı otonom ayarlarıdır. En fazla 100 ms eski, aynı CELL'e ait en az üç farklı kare en az 150 ms'ye yayılmalı. Duruş, hız ve kilit kaybında besleme kesilir. Yarım kalan darbe bir deneme sayılır. Her pencere en çok dört denemedir. Her darbeden sonra yeni kilit gerekir. Dört atışın fiziksel sonucunu gözle sayın. Yazılım parça çıkışını ya da skorunu ölçmez.

### 5. RED rotası ve ayrı etap deneyleri

Referans koordinatları inç ve derece cinsindendir. P3 son yönü görselleştiricinin referansıdır. Yerel yaklaşım ve geri çıkışta hedef 180° tutulur.

| End | X | Y | Heading | Reference from previous |
|---|---:|---:|---:|---|
| START |57.0443|7.7911|90|manual placement|
| P1 |57.2531|28.8989|89.4331|line|
| P2 |21.8777|46.105|124.0065|quadratic via (37.5709, 22.8446)|
| P3 |16.0297|46.0005|-178.9768|line|
| P4 |26.8902|111.1114|87.1579|quadratic via (25.1434, 75.9254)|
| P5 |56.3911|123.9039|23.4429|line|
| P6 |56.6522|108.7096|-89.0156|line|
| P7 |11.8526|106.7255|-177.4641|line|

- [ ] Robotun gövde, tampon, servo kolu ve köşelerinin süpürdüğü alanı tüm eğrilerde, dönüşlerde ve en kötü izinli bağlantı sapmasında ölçün. HIVE, FLOWER, saha sınırları, diğer robotlar ve park izi için pay bırakın. Merkez çizgisi açıklık kanıtı sağlamaz. RED rotasını BLUE olarak kullanmayın.
- [ ] `DRIVE_ENCODER_IMU_VISION` için `encodersVerified` yalnız ölçüm sonrası açılır. Kütle (massKg), ileri/yan azami hızlar (forwardIps, lateralIps) ve BRAKE altında negatif yavaşlamalar (forwardDecel, lateralDecel, inç/s²) gerekir. [Pedro Core 2.1.2](https://repo.maven.apache.org/maven2/com/pedropathing/core/2.1.2/) ilk kazançlarını düşük güçte robot üzerinde ayarlayın. Hedef ve yol başlangıcı toleranslarını ölçün. `connectionIn` ve `connectionRad` ölçülen pozdan güvenli bağlantı sınırlarıdır.
- [ ] **ITOBOT: Path Test** ile `testPath` ve `pathTestApproved` üzerinden tek etap seçin. P1, P2, P4, P5, P6, PARK için önceki noktadan başlayın. P4 başlangıcı P2 konumu ve 180°, doğrudan P6 başlangıcı P4'tür. INIT konumunu kontrol edin. P3 ayrı FLOWER denemesidir. Hedefte yön, son konum, son eğri parametresi ve 150 ms duruş kontrol edilir. Takipçinin bırakması tek başına başarı sayılmaz. Hedefe zorla poz ataması yapılmaz.
- [ ] `IMU_VISION_TIMED` yalnız tanılama içindir. `Calibration` kurucusunda kullanılacak etaplar için `timed.put(stage, new Leg(right, forward, durationMs))` kayıtlarını gerçek deneylerden doldurun. FACE yalnız IMU kullanır. Hareket süresi ve 150 ms duruş etap sınırına sığmalıdır. `timedVerified` kontrollü ölçüm gerektirir. XY gösterilmez, profil arızada kendiliğinden değişmez. Zamanlı geri çekilme sonunda lift DOWN konumunda kalır. Açıklığı elle kontrol edin.
- [ ] **ITOBOT: Flower Maneuver Test** başlangıcı P2. Başlangıçta liftin güvenli UP konumunda olduğunu doğrulayın. Önce `cycles=0` kullanın. Ön yükün bir kısmı içeride kalsa bile robotun kontrol ettiği toplamı mekanik olarak dört ile sınırlayın. Sıkışma ve dış yüzeylerde taşımayı da değerlendirin. Ancak bu koşul doğrulanınca `capacityLimited` kullanılabilir. Önce Test TeleOp ile Y = DOWN (0,0) komutunun mekanizmayı toplama konumuna açtığını, X = UP (1,0) komutunun geri topladığını operatör doğrulamalı. Yük altında `deployMs` ve `retractMs` sürelerini payla ölçün. Bu onay alınana kadar `deployDownVerified` kapalı kalır. `deployDownVerified`, `exitVerified` ve `flowerTestApproved` ayrı kontrollerdir. Bağlı liftin tüm hareketini tekrar sınayın.
- [ ] P3'ten +X yönünde güvenli geri mesafeyi `clearanceIn` olarak ölçün. P2 ve P3 arasındaki X farkı yalnız 5,848 inçtir. Daha fazla açıklık gerekiyorsa rotayı yeniden ölçün. Son yanal uçta dahi dönmeden geri çıkma ve P2 X toleransına dönme şarttır. Yaklaşma, tarama ve düz geri çıkış boyunca DOWN korunur. Ölçülen açıklık ve 150 ms duruş sonrası UP verilir. Hareketin tamamlandığını konum sensörü doğrulamıyor. P4 için en az `retractMs` boyunca hareketsiz beklenir. Lift açıkken açı bozulursa robot durur. STOP sonrası harekete elle müdahaleden önce yükü emniyete alın.
- [ ] Ölçülmüş `amplitudeIn` konum toleransından büyük olmalı. Genlik ve tolerans toplamı 2 cm'yi geçmemeli. Bu bir yazılım kesme sınırıdır. Kayma ve fren mesafesi için ayrıca pay gerekir. Yaklaşma ve tarama bütçesi 3 s. En çok iki sol–sağ–merkez çevrimi. Zamanlı tanılama gerçek genliği ölçemez.
- [ ] Orijinal P1–P7 geometrisi korunur. P3 sonrasında güvenli geri çıkış zorunludur. P4 eğrisi bu ölçülen konumdan başlar. İsteğe bağlı `directP6` seçimi P5'i atlar. P4–P6 merkez çizgisi yaklaşık 47,35 inçten 29,86 inçe iner. Yaklaşık 176° dönüşte tüm robot izini bağımsız doğrulamadan `directVerified` açmayın. Park P7'ye yalnız P6 bölgesinden girilir.

### 6. Otonom olay sırası ve yayın kararı

[Oyun ayrıntıları](https://ftc-resources.firstinspires.org/ftc/game/manual-10) ve [oyun kuralları](https://ftc-resources.firstinspires.org/ftc/game/manual-11) için etkinlikteki son güncellemeyi kontrol edin. Başlangıçta robot dört POLLEN ile temas eder. G407 aynı anda en fazla dört oyun parçası kontrolüne izin verir. G417 ve G418 kapsamında yalnız yukarı bakan CELL hedeflenir ve FLOWER altından yalnız POLLEN alınır. G402 rakip otonomuna müdahaleyi yasaklar. G305 gereği Driver Station AUTO sayacını 30 saniyeye ayarlayın.

| Olay | Yazılım üst sınırı | Geçiş koşulu |
|---|---:|---|
| START, iki atıcı, P1 | 5 s | Ölçülen varış ve duruş |
| FIRST | 6 s | RED CELL kilidi ve dört besleme denemesi. Kalan çevrim bütçesi yoksa yerinde duruş |
| P2, FACE | 5,5 s ve 2,5 s | Toplama öncesi konum, 180° ve duruş |
| DEPLOY | 3 s | DOWN (0,0) komutundan sonra `deployMs` bekleme |
| Intake, P3, tarama | Toplam 3 s, yanal adım başına 1,2 s | Yavaş giriş ve sınırlı tarama. Bütçe dolarsa enkoderle geri çıkış |
| RETREAT, RETRACT | Her biri 3 s | DOWN korunarak dönmeden geri çıkış, açıklık ve duruş sonrası intake kapalı, UP (1,0) ve `retractMs` bekleme |
| P4, P5, P6 | 7 s, 4,5 s, 5 s | Koridor ve ikinci atış konumu. Onaylı kısa rotada P5 yok |
| SECOND | En çok 6 s | Yeniden kilit ve en fazla dört deneme. Park rezervinde kesilir |
| PARK, DONE | 5 s | P7 varışı veya hata sonrası motorlar sıfır |

Süreler ayrı hata sınırlarıdır. Toplamları bir maç planı vermez. Başlangıçtan itibaren monoton saat ile en fazla 29 s uygulanır. Kontrol döngüsü ve Hub iletişim gecikmesi ölçülmelidir. Sıkışmış bir SDK çağrısı sırasında yazılım kesme zamanı garanti edilemez. Driver Station zamanlayıcısını açık tutun.

- [ ] P6'dan en kötü izinli görüş sapmasıyla park süresini ölçün. `parkMs` pay dahil 5 saniyeden kısa olmalı. `remainingCycleMs` tüm P2–P7 çevrimi için ölçülen kötü durum süresini park dahil kapsamalı. Ön yükten sonra yeterli süre yoksa robot orada durur. P6 öncesinden kestirme park yoktur.
- [ ] Kontrollü alanda azalan batarya, hedef kaybı, yanlış renk, HIVE devrilmesi, enkoder/IMU kaybı, geciken hareket ve her aşamada STOP sınayın. Enerjili kablo sökmeyin. Hata enjeksiyonunu test yapılandırmasında yapın. İlk hedef zaman aşımı durdurur. İkinci hedef zaman aşımı geçerli bağlantı varsa parka geçer. Tüm hareket arızalarında motorları kontrol edin. Lift son komutu koruyabilir.
- [ ] Bütün alt sistemler ve park ayrı ayrı geçince gözetimli tam rota denemesi için `redCompetitionApproved` açılabilir. Zaman, parça kontrolü, duruş ve mekanik açıklık tekrarlı gerçek koşul testleriyle kanıtlanana dek yarışma NO-GO. Onayları düzeltmeden başlangıç kilidini atlamayın.

Kayıt şablonu her denemede bir satır kullanır.

| Tarih, operatör, SHA | Donanım ve yük | Başlangıç / en düşük V | Etap ve süre | Hız, sapma, açıklık | Gerçek parça sayısı | STOP ve karar |
|---|---|---|---|---|---|---|
| | | | | | | |
