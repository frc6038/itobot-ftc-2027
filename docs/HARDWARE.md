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
- Main RT alone requests manual feed with the calibrated shared shaft at speed, a responsive right encoder and no hardware fault. Camera and alliance selection are optional in manual mode.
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
TeleOp. Main starts the validated shaft controller at START. Both feed modes require RT and a settled shaft speed. LB + RT also requires target lock.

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

**ITOBOT-COMPETITION-006 — Fiziksel kabul sırası.** Başlangıçta yalnız bağlı liftin mevcut hareket onayı korunur. Ortak mil hız hedefi ve kontrol katsayıları, atış menzili, enkoder dönüşümleri, rota ve süreler ölçülmemiştir. Her satıra tarih, operatör, commit, robot revizyonu, Hub firmware, batarya, ölçüm, gözlenen sapma ve karar yazın. Değişen donanım ve ayarların onaylarını geri alın. Alanı boşaltın, ilk denemelerde robotu sabitleyin, yüklü denemelerde güvenli bir atış alanı kullanın. Her adımda STOP deneyin. Kablo veya mekanizma müdahalesinden önce enerjiyi kesin.

### 1. Kablolama ve mevcut işlevler

- [ ] Yukarıdaki portları ve her motorun kendi enkoderini kontrol edin. Kontrolcü tek REV Control Hub ve bir Expansion Hub olmalıdır. Expansion motor yönleri 0–3 sırasıyla FORWARD, FORWARD, REVERSE, REVERSE. Lift sol Control 0 FORWARD, sağ Expansion 0 REVERSE. SDK isimlerini fiziksel Hub ile ayrı ayrı doğrulayın.
- [ ] DS3230 modelinin gerçek varyantı için [R502 ve R505](https://ftc-resources.firstinspires.org/ftc/game/manual-12) belgelerini kontrol edin. Konum servosu için 6 V değerlerinde en fazla 8 W mekanik çıkış ve 4 A kilitlenme akımı sınırlarını, besleme uyumunu ve iki servonun eşzamanlı yükünü inceleyin. Yazılımdaki hareket onayı ürünün kurala uygunluğunu kanıtlamaz.
- [ ] **ITOBOT: Test TeleOp** ile X/Y, basılı START, iki tuş birlikte, LT/RT ve çift tetik davranışını kontrol edin. Shooter ve feeder sıfırda kalmalı. Lift INIT ve START sırasında hareket etmemeli. STOP yeni servo konumu istemez. PWM torku kalabilir. Tek taraf PWM hatasında yük düşebilir. Yeniden kalibrasyon gerekirse yalnız bağlantı kolları sökülmüşken yukarıdaki **Lift Position Test** sırasını uygulayın.
- [ ] **ITOBOT Diag: Intake** içinde RT ileri, LT geri, ikisini bırakmak duruş, üst sınır %25. Bu tanılama ile TeleOp tetiklerinin işlevleri farklıdır.

<a id="odometry"></a>

### 2. Üç enkoder ve REV IMU ile sürüş ölçümü

1. Enerji kesikken FL sürtünmesini, bağlantıları ve rulmanları inceleyin. Şasiyi sehpaya alın. **ITOBOT: Drive Encoder Diagnostic** içinde START sonrası tuşları bırakın. LB+RB ile X FL, Y FR, A RL, B RR. Her darbe %15 ve en çok 700 ms. Hareketi gözle kontrol edin. FL, FR, RL kendi sayacını pozitif artırmalı. ±1 tik gürültü sayılır. RR motoru dönmeli, RR sayacı arızalı kabul edilir. Takılma, yön hatası veya çapraz kablolamada zemine geçmeyin. **ITOBOT Diag: IMU** ile montajı ve sola dönüşte pozitif yaw işaretini doğrulayın.
2. Oyun yüküyle boş ve düz alanda şasinin merkez izdüşümünü ve ileri eksenini bantla işaretleyin. Geri ve dönüş alanını da boşaltın. Ön ToF yalnız `Safety.FRONT_TOF_VERIFIED` onayıyla devrededir. Arkada ve yanda koruma yoktur. Güç vermeden log kaydını başlatın. `adb devices -l` ile doğruladığınız Robot Controller seri numarasını kullanın.

```sh
adb -s CONTROL_HUB_SERI logcat -v raw -s ITOBOT_ODOMETRY:I > odometry.txt
```

3. TeleOp **ITOBOT: Odometry Calibration** seçin. INIT, START, tuşları bırakın. Gamepad 1 üzerinde LB+RB ve tek D-pad yönünü basılı tutun. Yukarı ileri, aşağı geri, sağ saat yönü, sol saat yönünün tersi. İlk güç %15. X basılı %20, A basılı %25. Hız seçimini darbe boyunca değiştirmeyin. Bir darbe en çok 1,5 s, oturum 60 s. B veya arming tuşlarından birini bırakmak gücü sıfırlar. Frenlemeyi kaydetmek için durana kadar bekleyin. Yeniden başlatmak için iki tamponu, B ve yönleri bırakın. STOP oturumu bitirir. Arıza halinde nedenini araştırın. Süreler güvenlik sınırıdır.
4. Her güç ve yön için tekrarlayın. Tam duruştan tam duruşa merkez farkının ilk eksendeki izdüşümünü mezurayla ölçün (D metre, geri negatif). İlk eksene dik sapmayı ayrıca ölçün. Yön değişimini zemindeki iki doğrultudan açıölçerle okuyun. Birden fazla tur varsa sayın. CCW pozitif. Bu fiziksel açıyı radyana çevirip IMU toplam açısındaki değişimle karşılaştırın. Belirgin kavisli koşuyu düz ölçeğe katmayın. FL takılmasını katsayı ile örtmeyin.
5. Kayıtta `raw` sırası FL, FR, RL, RR. `used` seçilen kanallardır. RR yalnız ham kayıttır. `ns` monoton zaman, `yaw/dh/total` radyan, F ileri, R saat yönü. Komutlar yeni çıkışı, sayaçlar önceki hareketi gösterir. `delta`, `pairTicks` ve `dh` tek kontrol çevrimine aittir. Kayıt aralığı en az 50 ms, komut değişikliği ve son kayıtta ek satır vardır. Satırlar arası hesapta `raw` farkını işaretli 32 bit sarımla ve `ns` farkını saniye cinsinden kullanın. `coastMotion` sıfır güçte hareketi işaretler, frenlemede beklenebilir. Kalibrasyonsuz poz, hız ve metrik farklar NaN kalır. Voltaj yaklaşık 200 ms aralıklı son ölçümdür. `Δloops / Δt`, `loopMs` ve `maxMs` ile 50 Hz hedefini gerçek yükte kontrol edin.

#### Hesaplar ve kilit sırası

`auto/Calibration.java` içinde `layout=THREE_WHEEL_IMU_RR_EXCLUDED` kalsın. Onarım sonrası `FOUR_WHEEL_IMU` için bütün ölçümleri yeniden yapın. Çalışırken profil değişmez. SDK polariteyi zaten uygular. Üç enkoderde L=(FL+RL)/2 ve R=FR, dört enkoderde R=(FR+RR)/2.

| Alan | Ölçüm ve hesap |
|---|---|
| `forwardMetersPerTick` | D / ((L+R)/2) oranının tekrarlı düz gidiş ve dönüşlerde medyanı. Burada L ve R tik farkıdır. |
| `scale[]` | Başlangıçta 1. Yalnız bağımsız doğrulanmış kalıcı ölçü farkında tekerin medyan (D / Δtik) değerini ortak ölçeğe bölün. Sonraki hesaplarda her teker için metre = Δtik × ortak ölçek × scale[i]. |
| `trackMeters` | Yerinde dönüşlerde (R−L) / dışarıdan ölçülen işaretli açı (rad). L ve R metre. İki yönde pozitif ve tekrarlanabilir olmalı. Bu etkin değer zemine bağlıdır. |
| `maxTicksPerSecond`, `maxYawRate` | Tüm geçerli kanallarda en yüksek mutlak tik/s ve IMU rad/s. Kısa çevrimlerin ölçüm belirsizliği ve doğrulanmış payı dahil edin. |
| `maxPairMps`, `maxYawResidual` | Sağlıklı koşularda mutlak (FL−RL)/Δt ve (R−L)/(trackMeters·Δt)−Δyaw/Δt büyüklüklerinin üst sınırlarını ölçün. Dört kanalda FR−RR farkını da değerlendirin. Kalkış ve frenlemeyi dahil edin. Sürekli 400 ms aşım durdurur. |
| `stallPower` | Yüklü durumda her gerekli tekerin 400 ms içinde doğru yönde güvenilir biçimde en az iki tik ürettiği güç. Yol gücünden küçük olmalı. |
| `forwardMps`, `reverseMps` | Seçilen `pathPower` seviyesinde (varsayılan %20, X) kararlı bölgede v=(L+R)/(2Δt). İki yön için ayrı, tekrarlanabilir pozitif hız büyüklüklerini kullanın. Plato yoksa tahmin girmeyin. |
| `accel`, `decel` | Kalkışta ve komut sıfırlandıktan sonra BRAKE altında hız büyüklüğünün zamana göre eğimini ölçün. İki yönde erişilebilir ihtiyatlı pozitif büyüklükler (m/s²). |
| `turnRate`, `lookaheadMeters`, `abortMeters` | Güvenli dönüş hızı maxYawRate altında olmalı. Bakış mesafesini deneme geometrisi ve frenlemeye göre seçin. İzinli sapmayı robotun süpürdüğü alan, durma mesafesi ve kayma payı çıktıktan sonra belirleyin. |
| `positionTolerance`, `headingTolerance` | Sırasıyla inç ve radyan. Başlangıç yazılım sınırları 0,35 inç ve 2°. Saha ölçümüyle doğrulayın. |

Önce odometri alanlarıyla yeniden derleyin. Onayları kapalı tutarak farklı mesafelerde mezura ve açı testini tekrarlayın. Yön, artık hatalar, pasif sürüklenme ve gecikmeler kabul edilirse `encodersVerified` açılabilir. Yalnız güvenli izole saha, ölçülmüş sınırlar ve operatör onayıyla `pathTestApproved` açıp yeniden derleyin. Atıcı ve görev onayları bağımsızdır.

#### İzole yol deneyi

AUTO **ITOBOT: Navigation Path Test** içinde INIT sırasında D-pad sol/sağ seçer. Her koşuda (0,0) noktasına +Y yönünde yerleştirin. +X sağ, yön +X'ten CCW, başlangıç 90°. START tek senaryoyu çalıştırır. B iptal eder. STOP her zaman kullanılabilir. Her denemede dışarıdan son poz, açı, tepe sapma ve fren mesafesini ölçün. İlk hatada sonraki denemeye geçmeyin.

| Sıra | Senaryo ve hedef (metre) |
|---|---|
| 1–2 | FORWARD (0,1) ve REVERSE (0,−1) |
| 3–4 | TURN_90 sola 90° ve TURN_180 yarım tur |
| 5–6 | CURVE (0.6,0.6) ve REVERSE_CURVE (−0.6,−0.6). Son yön 0° |
| 7 | S_CURVE (0.5,1). Son yön 90° |
| 8 | MULTI (0,0.6) ardından (0.5,1.1). Son yön 0° |
| 9 | FINAL_HEADING (0,0.6) ardından 0° |

`Settled` için son konum ve yön toleransta, güçler sıfır, hız 0,025 m/s ve açısal hız 5°/s altında 150 ms kalmalı. Etap sınırı 12 s ve toplam 29 s. Sapma, hedefi aşma, geçersiz sensör, engel koruması veya süre aşımı başarısızlıktır. Yazılım sonucu fiziksel kabul yerine geçmez.

<a id="shared-shaft"></a>

### 3. Tek sağ enkoderle ortak mil kalibrasyonu

İki motor aynı mile bağlıdır. Expansion Hub motor 1 `shooterLeft` FORWARD, motor 2 `shooterRight` REVERSE, motor 3 `feeder` REVERSE. Sağ motor enkoderi sağ motorun enkoder girişinde kalır. Sol enkoderden konum veya hız okunmaz. İki atıcı motoru `DcMotorEx` ve `RUN_WITHOUT_ENCODER` kullanır. Aynı normalize güç komutu iki motora gider. SDK yönü bir kez uygular.

**ITOBOT: Shooter RPM Tuning** yalnızca boş mekanizma içindir. Robotu sabitleyin, atış hattını boşaltın ve hareketli parçalardan uzak durun. Başlamadan motorların ve milin referans hız denemesine mekanik olarak uygunluğunu kontrol edin. Intake ve feeder bu modda kapalıdır. B, gerekli tuşlardan birini bırakmak veya çelişen seçim durdurur. Her seçimden önce LB, RB, X, A, Y, B tuşlarını bırakın. Sağ enkoder en az 200 ms boyunca sıfır hız ve değişmeyen pozisyon bildirdiğinde `rest armed` açılır. Sonra iki tamponu tutup bir seçim tuşuna basılı tutun.

| Sıra | Gamepad 1 | Beklenen sonuç |
|---|---|---|
| 1 | LB + RB + X | Sol motor %15, sağ motor sıfır güçte FLOAT. En çok 500 ms içinde sağ enkoder pozitif hız ve artan sayım göstermeli. |
| 2 | Tümünü bırakıp duruş sonrası LB + RB + X | Sağ motor %15, sol motor sıfır güçte FLOAT. Aynı yönde pozitif sağ enkoder hareketi gerekli. |
| 3 | Tümünü bırakıp duruş sonrası LB + RB + A | Tam şarjlı paketle iki motora aynı 0,95 komut. En çok 10 s. Kararlı pencere ve aday katsayı kaydedilir. |
| 4 | Ayarları girip yeniden derleyin, iki X kontrolünü tekrarlayın, ardından LB + RB + Y | Aynı PI denetleyicisini en çok 10 s sınayın. `VALIDATED=false` kalır. Besleyici kullanılamaz. |

- [ ] İki X darbesinde de gerçek dönüşün istenen atış yönünde olduğunu gözle doğrulayın. Boştaki motor deney sonunda BRAKE'e döner. Ters hareket, sayım kaybı veya bağlanma varsa durun. Enerjiyi kesip mekanik bağlantıyı ve kabloları denetleyin. İki X doğrulaması aynı oturumda geçmeden A ve Y başlamaz. Milin dönmesi çalışma sırasında her bir motorun ayrı ayrı sağlıklı olduğunu göstermez.
- [ ] A sırasında bataryanın başlangıç ve en düşük gerilimini, hız tepesini ve kararlı pencereyi kaydedin. İlk 1,5 s sonrasında en az 1,5 s ve 10 ayrı örnek gerekir. Tepe-tepe farkı minimum hızın %6'sını aşarsa pencere yenilenir. İlk kararlı pencere ortalama tick/s, tepe-tepe değişim, ortalama gerilim ve desteklenen sol/sağ akımlar ile RAM'de tutulur. Yeni seçimden önce değerleri kaydedin. Gerilim okumaları arasında en düşük geçerli Hub değeri kullanılır. Herhangi bir okuma [REV Expansion Hub giriş aralığı](https://docs.revrobotics.com/duo-control/control-system-overview/expansion-hub-basics) olan 8–15 V dışındaysa deney durur. Bu aralık bataryanın tam dolu olduğunu kanıtlamaz.
- [ ] Aday `FEEDFORWARD = 0.95 × ortalama V / ortalama tick/s`. Bu tek çalışma noktasından elde edilen yaklaşık değerdir. Sürtünme, yük ve batarya düşümüyle değişebilir. Adayı otomatik kaydetmeyin. Farklı paketlerle tekrarlayın. Hedefi düşük çalışma geriliminde ve gerçek yükte de korunabilen hızdan seçin. Besleme gerilimi yetmezse PI hedef hızı koruyamaz.

#### RobotConfig.Shooter alanları

| Alan | Nasıl belirlenir |
|---|---|
| `SHARED_TARGET_TPS` | Tek pozitif hedef, sağ enkoder tick/s. Boşta tepe hızını doğrudan kullanmayın. |
| `FEEDFORWARD` | A penceresindeki adaydan başlayıp Y ile doğrulanan V/(tick/s). |
| `KP` | Hız hatası başına oransal düzeltme, V/(tick/s). Ölçümle pozitif değer belirleyin. |
| `KI` | Hız hatasının zaman integraline uygulanan katsayı, V/tick. Y deneyinde oransal ayar için sıfır seçilebilir. Yarışmada pozitif olmalıdır. |
| `MAX_POWER` | Deneyle doğrulanan normalize üst sınır, 0'dan büyük ve en çok 1. A ve X sabit tanılama komutlarına uygulanmaz. |
| `RIGHT_TICKS_PER_FLYWHEEL_REV` | İsteğe bağlı. Birkaç tam atış tekeri devrindeki sağ enkoder sayım farkını devir sayısına bölün. RPM = 60 × tick/s / etkin sayım. Ölçülmediyse NaN bırakın. |
| `LEFT_MAX_AMPS`, `RIGHT_MAX_AMPS` | İsteğe bağlı bağımsız üst sınırlar. Kalkış, normal yük ve toparlanma akımlarını ölçmeden NaN bırakın. Ayarlı kanalda aşım veya kullanılamayan ölçüm durdurur. Yazılım akım denetimi fiziksel koruma yerine geçmez. |
| `VALIDATED` | Yön, tork katkısı, hız, akım, batarya ve STOP deneylerinden sonra kontrollü yüklü kabul için açılır. Bu sürümde false. |

- [ ] Y ekranında hedef, ölçüm, hata, ortak güç, normalize FF ve PI katkıları, gerilim, akımlar, hazır ve toparlanma durumlarını izleyin. Hata = hedef − ölçüm. Komut = (FEEDFORWARD × hedef + KP × hata + KI × ∫hata dt) / V. Çıkış sıfır ile kalkışta kademeli artırılan `MAX_POWER` arasında sınırlıdır. Doyum yönünde integral büyümez. Kontrol en az 15 ms aralıkla güncellenir. İntegral ve kalkış adımı en çok 50 ms kabul edilir. Kalkış üst sınırı en az 500 ms kontrol süresinde açılır. Sağ enkoderde hem hareket hem pozitif hız görülene kadar kapalı çevrim komutu %15 ile sınırlandırılır. Önce oransal tepkiyi, sonra sürekli hatayı ve toparlanmayı ayrı deneylerle ayarlayın.
- [ ] Hazır durumu için 200 ms boyunca ±%3 gerekir. ±%5 dışına çıkınca besleme kesilir. Yeniden hazır olmak için yine 200 ms gerekir. Başlangıçta 500 ms içinde hareket gelmezse, hareketten sonra hız veya sayım kaybolursa, geri bildirim aralığı 150 ms'ye ulaşırsa, yön tersse, kapalı çevrimde hız hedefi %15'ten fazla aşarsa veya 4 s boyunca hız tutulamazsa sistem durur. Mod veya kanal hatası da kilitlenir. Arızayı giderip yeniden INIT yapın. STOP ve arıza denetleyiciyi sıfırlar.
- [ ] Tanılamada kararlı sonuçları ve STOP'u doğrulayın. Kontrollü Main testinde gerçek atış yüküyle hız düşüşü, toparlanma, akımlar ve besleyici kesilmesini ölçün. Başarısızlıkta `VALIDATED=false` durumuna dönün. Görüş ve otonom onaylarını ayrı tutun.

### 4. Görüş ve ilk yüklü atış

- [ ] **ITOBOT Diag: Vision** içinde START sonrası D-pad sol RED veya sağ BLUE. Ham ilk algı ile Eligible CELL alanını ayırın. SDK 12 kümeleri RED SCORING 30–33, RED AUDIENCE 34–37, BLUE AUDIENCE 38–41 ve BLUE SCORING 42–45. Kamera dik ve atış ekseninde olmalı. Roll mutlak değeri 90° altı bir yön kestirimidir. Devrilen HIVE, ters CELL, örtülme, yanlış ittifak, iki uygun küme ve görüntü kesintisini deneyin.
- [ ] **Main manuel** için önce sistemi boşaltın ve güvenli bir atış alanı seçin. Ortak mil hedefini ve PI ayarlarını kontrollü test derlemesinde `Shooter.VALIDATED` ile onaylayın. START ile ortak milin iki motoru çalışır. Kamera ve ittifak olmadan RT'yi deneyin. Besleyici yalnız mil hazırken ve iki motor ile besleyici kanalı geçerliyken çalışmalı. RT bırakıldığında, LT ile birlikte basıldığında, hız düştüğünde veya donanım hatasında kesilmeli. Hız toparlanınca yalnız RT hâlâ basılıysa besleme yeniden başlayabilir. Feeder kanalının devre dışı kalması veya mod kaybı atıcıları da durdurur. Hatanın nedenini giderip yeniden INIT yapın.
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

**Donanım kilidi.** P1 düz, P2 ve P4 Bézier, P5–P7 doğrusal referanslardır. P2 ve P4 giriş teğetleri, P5–P6 ile P6–park yön değişimleri ve opsiyonel doğrudan P4–P6 bağlantısı gövdenin dönüş alanı ölçülmeden kullanılamaz. Bağımsız yön interpolasyonu kaldırıldı. Görüş yalnız yerinde dönebilir. Sonraki yol ölçülen pozdan başlamalı ve bağlantı hatası sınırda kalmalıdır. Park için P6 yaklaşımı gerekir. RED rotasını BLUE olarak kullanmayın.

P3 yerel düz yaklaşım gerektirir. P2 ve P3 arasında yaklaşık 5,848 inç X ve 0,105 inç Y farkı vardır. LEFT, RIGHT ve CENTER eski yanal taramadır. Üçü de hata verir. Tarama yerine lift açıkken dönüş yapılmaz. Yeni toplama geometrisi, gövde ve lift izi, düz geri çıkış açıklığı, mekanik kapasite ve süreler doğrulanana kadar **ITOBOT: Flower Maneuver Test** ve **ITOBOT: Auto Competition** hiçbir ayar kombinasyonuyla başlatılamaz. Lift komutu yaklaşma öncesi DOWN, geri çıkış boyunca DOWN, ölçülen açıklık ve duruş sonrası UP olmalı. P4 için toparlanma süresi beklenmeli. Operatör fiziksel yönü doğrulamalıdır.

### 6. Kilitli görevin referans sırası ve süre bütçesi

[Oyun ayrıntıları](https://ftc-resources.firstinspires.org/ftc/game/manual-10) ve [oyun kuralları](https://ftc-resources.firstinspires.org/ftc/game/manual-11) için etkinlikteki son güncellemeyi kontrol edin. Başlangıçta robot dört POLLEN ile temas eder. G407 aynı anda en fazla dört oyun parçası kontrolüne izin verir. G417 ve G418 kapsamında yalnız yukarı bakan CELL hedeflenir ve FLOWER altından yalnız POLLEN alınır. G402 rakip otonomuna müdahaleyi yasaklar. G305 gereği Driver Station AUTO sayacını 30 saniyeye ayarlayın.

| Olay | Yazılım üst sınırı | Geçiş koşulu |
|---|---:|---|
| START, ortak mil hız kontrolü, P1 | 5 s | Ölçülen varış ve duruş |
| FIRST | 6 s | RED CELL kilidi ve dört besleme denemesi. Kalan çevrim bütçesi yoksa yerinde duruş |
| P2, FACE | 5,5 s ve 2,5 s | Toplama öncesi konum, 180° ve duruş |
| DEPLOY | 3 s | DOWN (0,0) komutundan sonra `deployMs` bekleme |
| Intake, P3, tarama | Toplam 3 s, yanal adım başına 1,2 s | Eski tarama yasak. Yeniden tasarım gerekiyor |
| RETREAT, RETRACT | Her biri 3 s | DOWN korunarak dönmeden geri çıkış, açıklık ve duruş sonrası intake kapalı, UP (1,0) ve `retractMs` bekleme |
| P4, P5, P6 | 7 s, 4,5 s, 5 s | Koridor ve ikinci atış konumu. Onaylı kısa rotada P5 yok |
| SECOND | En çok 6 s | Yeniden kilit ve en fazla dört deneme. Park rezervinde kesilir |
| PARK, DONE | 5 s | P7 varışı veya hata sonrası motorlar sıfır |

Süreler ayrı hata sınırlarıdır. Toplamları bir maç planı vermez. Başlangıçtan itibaren monoton saat ile en fazla 29 s uygulanır. Kontrol döngüsü ve Hub iletişim gecikmesi ölçülmelidir. Sıkışmış bir SDK çağrısı sırasında yazılım kesme zamanı garanti edilemez. Driver Station zamanlayıcısını açık tutun.

- [ ] P6'dan en kötü izinli görüş sapmasıyla park süresini ölçün. `parkMs` pay dahil 5 saniyeden kısa olmalı. `remainingCycleMs` tüm P2–P7 çevrimi için ölçülen kötü durum süresini park dahil kapsamalı. Ön yükten sonra yeterli süre yoksa robot orada durur. P6 öncesinden kestirme park yoktur.
- [ ] Kontrollü alanda azalan batarya, hedef kaybı, yanlış renk, HIVE devrilmesi, enkoder/IMU kaybı, geciken hareket ve her aşamada STOP sınayın. Enerjili kablo sökmeyin. Hata enjeksiyonunu test yapılandırmasında yapın. İlk hedef zaman aşımı durdurur. İkinci hedef zaman aşımı geçerli bağlantı varsa parka geçer. Tüm hareket arızalarında motorları kontrol edin. Lift son komutu koruyabilir.

Kayıt şablonu her denemede bir satır kullanır.

| Tarih, operatör, SHA | Donanım ve yük | Başlangıç / en düşük V | Etap ve süre | Hız, sapma, açıklık | Gerçek parça sayısı | STOP ve karar |
|---|---|---|---|---|---|---|
| | | | | | | |
