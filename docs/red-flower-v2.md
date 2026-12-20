# RED FLOWER V2 rota incelemesi

**NO-GO.** V1 kaynağı ve yürütme kilitleri korunur. Bu dal yalnızca JVM karşılaştırması ve bu raporu ekler. APK'da yeni bir sürüş modu yoktur. RED FLOWER V1 seçilirse fiziksel robot ilk atışı yapıp durur.

## Karar verileri

Tüm süreler saniye. F ileri, R geri. Yön dizileri her iki nokta arasındaki boyuna komutları gösterir. Açılar en kısa şasi dönüşlerinin mutlak toplamıdır. START'ta 270° ve P1'de arka atış için yaklaşık 270,5615° hedeflendi. 1° altındaki yön farkı toplam açıda var, ayrıca pivot süresi eklenmedi. Görüntü düzeltmesi için ek dönüş öngörülmedi.

| Yol | Yönler | İnç | Derece | Düz | Pivot | İlk hizalı kare | Seri besleme başlangıcı | Eşzamanlı besleme başlangıcı | Kullanılabilir besleme |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| A, V1 yönleri | RFFFRRRF | 163,156 | 542,248 | 17,76 | 15,28 | 43,02 | 46,02 | 43,02 | 0 |
| A, en kısa dönüş | RRRFRFFF | 163,156 | 534,097 | 17,76 | 15,16 | 42,90 | 45,90 | 42,90 | 0 |
| B | RFFRRF | 138,737 | 316,589 | 13,96 | 9,60 | 33,54 | 36,54 | 33,54 | 0 |
| C | RFFRR | 117,419 | 316,027 | 11,76 | 9,60 | 31,34 | 34,34 | 31,34 | 0 |

A yolu START–P1–P2–P3–P4–P3–P2–P1–START. B her iki yönde P2'yi atlar. C aynı kestirme ile P1'de biter. FLOWER'a ileri giriş ve geri çıkış, START duvarında yarım dönüş yasağı uygulandığında A/B/C için 16/4/4 yön dizisi kalır. Toplam pivot süresi en düşük olanlar seçildi. A'nın yeni yönleri yalnızca 120 ms kazandırdı.

B ve C'de P1–P3 doğrusu 33,445745 inç, şasi açısı iki yönde 147,109740°. Gidiş pivotları −123,451733° ve +34,281081°, dönüştekiler −34,281081° ve +123,451733°. P1'de ikinci atış için son pivot zorunlu. Ters diyagonal seçimi 56,548267° ve 145,718919° gerektirir. Her iki seçimde de V1'in 70–110° denetimi geçilemez. Testler her düz sürüş ve dönüş komutunu tek başına değerlendirir. Robot üzerindeki denetimler korunur.

### Zaman hesabı

FlowerV2StudyTest, MotionPrimitive.Straight ve Turn için V1'in 20 ms sentetik tepkisini kullanır. Güç sınırları 0,60 ve P3–P4 hattında iki yönde 0,35. Hareketsizlik kontrolleri, ayrı ayrı 4500/5000 ms hat/pivot kesmeleri ve sensör kontrolleri korunur. Her bacak ideal duruştan ayrı ölçülür. Sonuçlar 29 s sonrasına uzatılan robot koşusu veya konum doğrulaması değildir. V1 yönlerinde 43,02 s ile [önceki 43,90 s](red-flower-v1.md) farkı, bağımsız bacak hesabının biriken hız, yön ve konum hatalarını taşımamasından kaynaklanır.

| Yön seçimi | İlk güce kadar | İlk güçten ilk tepe komutuna | Son güç kesiminden duruşa |
|---|---:|---:|---:|
| A (iki seçim) | 4,60 | 5,32 | 6,88 |
| B | 3,28 | 3,48 | 4,88 |
| C | 2,96 | 3,22 | 4,36 |

Bu alt süreler düz ve pivot toplamlarına dahildir. İlk tepe komutuna kadar geçen süre komut rampasını gösterir. Güç kesilmeden önceki yavaşlama sürüş süresindedir. C'de yalnızca harekete başlama ve fren sonrası bekleme toplamı 7,32 s. İlk 9 s, beş düz hat ve dört pivot 30,36 s tutuyor. C'de düz hatlar 2,20 + 2,72 + 2,06 + 2,06 + 2,72 s, pivotlar 3,14 + 1,66 + 1,66 + 3,14 s.

Karşılaştırma için ilk atış 3 + 6 s. P3 pivotundan sonra DOWN 0,40 s, intake ön çalışması 0,16 s, dönüş sonunda UP 0,40 s, ilk hizalı kare 0,02 s. Bunlar V1 test varsayımları. V1 hizalama sınırı 2,20 s. Dönüşte lift açık, intake çalışır ve feeder kapalı kalır. Eşzamanlı senaryo ikinci 3 s hızlanmanın tamamının dönüşle örtüştüğü iyimser sınırdır. Elektrik ve mekanik izin kapalıdır. Tablodaki besleme başlangıçları zaman sınırı olmasaydı mümkün olabilecek en erken anlardır. Besleme penceresi 29 s eksi başlangıç eksi 0,25 s, 0–6 s aralığına kırpılır. V1 ayrıca son 150 ms'yi kapatma için ayırır.

### Fiziksel kayıtlarla karşılaştırma

[SAFE AUTO oturum A](timed-auto.md) ilk geri sürüşlerinde yaklaşık 987,5 ve 2054,75 tik için 1393 ve 2244 ms güç kaydedildi. Yalnız bu aralıktaki geri hatlar için doğrusal ara değer alındı. Kayıttaki %65 tepe V1'in %60 sınırından yüksek. Güç süresine 400 ms süzülme ve iki 250 ms duruş eklendi. Diğer hatlarda sentetik değerler korundu. 35,60° / 2263 ms, 61,16° / 2898 ms ve yaklaşık 180° / 5740 ms dönüşlerinden parçalı doğrusal tahmin alındı. 34,28° için 1,32° dışa uzatma var. Her pivota iki 250 ms duruş eklendi. Örnek aralıkları yaklaşık 100–130 ms. Bu modelde en iyi yönlerin toplam pivot süreleri A 24,36, B/C 15,24 s. Karma hizalama tahminleri sırasıyla 51,93, 38,95 ve 36,75 s. **Bunlar ölçülmüş V2 süreleri değildir.** Eski kayıtlarda hedefler, güç ve yerleşim farklıdır.

## Geometri ve atış

* [Saha modelindeki](https://ftc-resources.firstinspires.org/ftc/game/manual-09) merkez çerçevesinin 49,46 × 38,95 inç tabanına karşı diyagonal eksenin en küçük dik uzaklığı 13,4487 inç. Tam 15,5822 × 16 inç dikdörtgenin dış yarıçapı 11,1670 inç. Böylece her iki yönde diyagonal ve uç pivotları için çerçeveye muhafazakâr pay 2,2818 inç. P1'de orta çizgi payı 2,1179 inç. Tam dönüş diski duvarları ve dört FLOWER kutusunu kesmez. Ölçülmemiş açık lift bu hesaba dahil değildir.
* [V1 taraması](red-flower-v1.md) ortak hatlar için geçerlidir. P4'te gövde–FLOWER açıklığı 2,0467 inç, duvar payı 8,0467 inç. START'ta 270° ile sıfır pay ve 270,5615° sabit başlıkla 0,0780 inç taşma var. Tüm adaylarda çıkış geçişi, A/B'de ayrıca açık liftle dönüş ve son hizalama doğrulanmalıdır.
* P1 konumu için [G402 ve G417](https://ftc-resources.firstinspires.org/ftc/game/manual-11) kapsamında özel bir atış yasağı bulunmadı. Rakip otonomuna müdahale edilemez ve yukarı bakan CELL hedeflenmelidir. [Başlangıç düzeni](https://ftc-resources.firstinspires.org/ftc/game/manual-10) ilk atıştan sonraki HIVE durumunu kanıtlamaz. P1, START'tan yaklaşık 21,32 inç daha ileridedir. Eski 1797715550645 oturumu RED SCORING gördü ve atış yapmadı. RED AUDIENCE için menzil, çıkış açısı, hatasız geçiş, kamera kilidi ve isabet kanıtı yoktur. C kabul edilmedi.
* Açık liftin tüm izi ve düşey açıklığı, iki servo beklemesi, G407 dört parça kapasitesi, G418 alt açıklıktan toplama, konum toleransı ve eşzamanlı elektrik yükü ölçülmelidir. Hiçbir fiziksel izin açılmadı.

Tekrarlama için `./gradlew --offline :TeamCode:testDebugUnitTest --tests '*FlowerV2StudyTest'` çalıştırılır. Profil ve rota satırları TeamCode/build/test-results/testDebugUnitTest içindeki XML çıktısındadır.
