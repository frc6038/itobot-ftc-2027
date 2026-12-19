# ITOBOT: SAFE AUTO

Kırmızı taraf için tek atış noktası. Başlangıç (58.924, 7.7911, 90°), P1 (58.7151, 29.1077, 90.5613°), Point2 (32.6338, 41.4057, 154.755°), PARK (10.9649, 97.3269, 111.1808°). Konumlar inç. Üç düz hattın toplamı 2.797190 m. P1’de şasi −89.4387° yönüne döner. Kamera düzeltmesi eski optik merkeze bir kez uygulanır. Kabul edilen atış ekseni bu çerçevede ölçülür.

P1’den nominal çıkış için durarak yapılan dönüşlerin mutlak toplamı aşağıdadır. Son PARK yönü dahildir.

| P2 | P3 | Toplam |
|---|---|---:|
| İleri | İleri | 159.3805° |
| Geri | İleri | 200.6195° |
| İleri | Geri | 432.2321° |
| Geri | Geri | 287.7679° |

P2 geri yönü −25.245° ilk dönüşü kısaltır. Point2 ve PARK dahil en kısa nominal seçenek ileri/ileri. Yazılım gerçek çıkış yönüyle dört maliyeti kaydeder. Yalnız ileri/ileri prova edilir ve onaylanabilir. Görüş düzeltmesi sıralamayı değiştirse bile doğrulanmamış geri sürüşe geçilmez.

## Sürüş gücü ve kayıtlar

SAFE-AUTO-003 sürüş ve ortak IMU/görüş dönüşlerinde 1,0 normalize komuta izin verir. Bu değer motor torku ölçümü değildir. Hız hatası ve kalan mesafe komutu belirler. Tahmini frenleme, sınırlı son düzeltme ve duruş kontrolleri korunur. [19 Aralık hız ve fren kayıtları](straight-tick-test.md) önceki sürümlere aittir. Yeni ayarın fiziksel duruşu ve park süresi henüz doğrulanmadı. Kalıcı mesafe profili değişmez.

USB üzerinden son başarısız SAFE AUTO hareket kaydını almak ve son satırını görmek için `./scripts/latest-auto.sh --failed-safe` çalıştırın. Son satırdaki ABORT nedenini ve hemen önceki evre, enkoder, yön ve güç kayıtlarını birlikte değerlendirin.

## Erken duruş düzeltmesi

SAFE-AUTO-004 ile P1, Point2 ve PARK düz sürüşlerinde fren sonrası 250 ms hareketsizlik beklenir. Robot hedefin 40 tikten fazla gerisinde ve en çok 200 tik uzağındaysa, başlık ve sensörler geçerliyken ileri yönde hassas yaklaşma yapılabilir. Aşırı geçişte geri manevra yoktur. Varış için gerçek uç noktaya uzaklık yine en fazla 40 tik olmalıdır.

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

## Saha sırası

1. Önce mekanik inceleme yapın. [Önceki kayıtlar](competition-path-dry-run.md) sol dönüşlerde 571, 562 ve 613 tik FL/RL farkı, aynı koşuların düz bölümlerinde 1, 5 ve 2 tik gösteriyor. Eşit sol komutla görülen farkın nedeni belirlenmedi. Sol roller, rulman, yük, sürtme ve enkoder kablolarını denetleyin. Güvenli ayrı dönüş tanısında iki yönde fiziksel merkez kaymasını zemin işareti ve IMU ile karşılaştırın. SAFE dönüşlerinde 40 tik merkez sapması ve ayrıca mevcut düz sürüşteki 60 tik FL/RL fark sınırı uygulanır. Katsayılar değiştirilmedi. Sorun sürüyorsa rota NO-GO. RR motoru aktif, enkoderi hariç. FL/FR/RL, DOWN/RIGHT, dört motor ve yönleri doğrulanmalı. Ön ToF varsayılan olarak doğrulanmamış. Tüm hatları ve robotun çıkıntılarıyla süpürdüğü dönüş alanlarını boş bırakın.
2. **ITOBOT: SAFE AUTO** → INIT. İlk kullanımda profil yoksa son başlatılmış Competition Path Dry Run MEASURE kaydı okunur. COMPLETE, Settled, sıfır motor çıkışı ve gerçek FL/FR/RL farkları doğrulanır. Yalnız INIT ve STOP yapılmış kayıtlar atlanır. Ekrandaki oturumun 265 mm ölçülen koşu olduğunu doğrulayın. DRIVE için RT+Y aynı anda profili kaydeder ve yerleşimi onaylar. Mesafe girişi gerekmez. Ölçek `0.265 / ((FL + 2 × FR + RL) / 4)` m/tik. 400 hedefi hesapta kullanılmaz.
   - Yalnız kayıt eksik, hatalı veya başka bir ölçüme aitse INIT sırasında X ile MEASURE seçin. Düz ve boş parkurda referansı işaretleyin. RT+Y, bırakın, START, LB/RB/A serbestken bekleyin ve sonra üçünü basılı tutun. B, bırakma veya STOP keser. Başlatılan yeni ölçüm eski profili geçersiz kılar.
   - MEASURE COMPLETE sonrasında STOP. Aynı referanstan gerçek ilerlemeyi ölçün. Aynı SAFE AUTO içinde tekrar INIT yapın. Yeni mesafeyi kontrol edin. Gerekirse ↑/↓ 1 mm, RB 10 mm, LB 100 mm değiştirir. 100–600 mm, 360–440 tik ve hat başına en fazla 5000 tik gerekir. RT+Y ile kaydedin. Tuşları bırakın, başlangıca yerleştirdikten sonra ayrı RT+Y ile DRIVE onayı verin. Ret nedenleri STOP’a kadar ekranda kalır.
3. **ITOBOT: SAFE AUTO** → INIT. Gamepad 1 D-pad ←/→ DRIVE, ACCEPT, AUTO seçer. ACCEPT ve AUTO için ↑/↓ ile gerçekten yüklenen ve beslenebilir sayıyı girin (1–4). Her seçimde sayaç sıfırlanır. [FIRST G407](https://ftc-resources.firstinspires.org/ftc/game/manual-11) kontrol sınırını ve etkinlikteki güncel yükleme kuralını kontrol edin. RT’yi tam basılı tutup Y’ye basmak yerleşimi, mekanik kontrolü, boş alanları ve sayımı onaylar. Tüm tuşları bırakın. READY bekleyin. Seçimi değiştirmek için STOP ve yeniden INIT.
4. **DRIVE** başlangıç pozunda, yük olmadan. START sonrası LB, RB, A serbest, ardından üçünü birlikte basılı tutun. Birini bırakmak, B veya STOP keser. Kamera, atıcı, besleyici, intake ve lift açılmaz. P1 arka dönüşü dahil rotanın tamamını ölçün. Her duruşta fiziksel konum ve yönü ölçün. PARK toleransı 40 tik karşılığı ve 3°. Sapma, engel, sürtme veya süre aşımı varsa onay vermeyin.
5. **ACCEPT** için robotu P1’e −89.4387° yönünde yerleştirin. Atış hattını ve ince dönüş alanını boşaltın. DRIVE ile aynı START ve basılı tutma işlemi. Bu mod ince dönüş ve gerçek besleme yapabilir. PARK yapmaz. Yalnız RED SCORING, güncel kareler, doğrulanmış mesafe, duruş ve hazır ortak mil ile besleme açılır. Sağ enkoder 3400 tik/s, iki motor aktif. Her darbenin tek parça çıkardığını gözleyin. Kesilen darbe tekrar denenmez.
6. **AUTO** başlangıç pozunda, DS AUTO sayacı 30 s. READY sonrası kontroller serbestken START. Maçta gamepad kullanmayın. Gerektiğinde DS STOP. Yazılım START anından itibaren 29 s ile sınırlıdır. Hedef veya zaman kaybında geçerli çıkışla PARK denenir. Kritik sürüş, konum, IMU veya mil hatasında ABORT. AUTO COMPLETE, PARK duruşunu belirtir. NONE, PARTIAL ve PULSES_COMPLETE besleme durumudur. Darbe sayısı skor kanıtı değildir.

## Fiziksel onaylar

`SafeMission.Approval` içinde yalnız ölçülmüş değerleri değiştirip yeniden derleyin. Sürücü onayı bu kilitleri açamaz. FLOWER ayarı gerekmez.

- ACCEPT öncesinde intake kapalıyken tek başına feeder işlevi doğrulanmalı. [Donanım kaydı](HARDWARE.md) ayrı aktüatörleri gösteriyor. Ana TeleOp RT ile ikisini de kullanıyor. Mekanik bağımsızlık kanıtı yok. Intake gerekiyorsa `feederAloneVerified` kapalı kalır. Güvenli mekanik karakterizasyon sonrası tek indeks `c.pulseMs`, asgari yeniden kurma `c.gapMs`, düzeltilmiş kamera çerçevesinde `c.aimOffsetRad`, `c.minRangeMeters`, `c.maxRangeMeters`, `c.aimVerified` ve `feederAloneVerified` gerekli.
- AUTO öncesinde kayıtlı DRIVE koşularındaki `elapsedMs - departureMs` farkını END satırından alın. En yavaş geçerli koşuya görüş düzeltmesi sonrası ilave dönüş, durma, gerilim ve yük değişimi için fiziksel olarak doğrulanmış pay ekleyin. P1 çıkış dönüşü, P2, Point2 dönüşü, P3, son yön ve yerleşmenin tamamını kapsayan üst sınırı `c.parkMs` olarak girin. 29 s içinde güvenilir sonuç alınamıyorsa AUTO kapalı kalır. `c.parkingVerified`, `forwardRouteVerified` ve başarılı ACCEPT sonrası `scoringVerified` gerekir. Donanım veya saha değişirse onayları kaldırıp yeniden ölçün.
