# ITOBOT: Vision Cross Test

## Sınırlar ve rota

Bu tanılama yalnızca sürüş, IMU ve Webcam 1 kullanır. Atıcı, besleyici, intake ve lift başlatılmaz. P4 Bézier eğrisi ve P5 doğru parçası inç cinsindendir. Tekerlek çapı, dış aktarma ve metre/tick doğrulanana kadar bu geometriden fiziksel mesafe çıkarılmaz. Geçici CORNER dizisi 400 tick ileri, sola 90°, 400 tick ileridir. İkinci düz parça hedef bölgesine yaklaşmadır. Hedef bu parçanın sonunda arka kameradan görünmelidir. Rota tam saha geçişini doğrulamaz.

Ön ToF doğrulanmamıştır. Arka yaklaşma için de engel algılama varsayılmaz. Dönüşte gövdenin süpürdüğü alan dahil rotanın iki yönünü boş tutun. Her hareket boyunca LB + RB + A basılı kalmalıdır. B, bu üç düğmeden birini bırakma veya FTC STOP hareketi sonlandırır. Başarı ya da iptal sonrasında otomatik tekrar yoktur.

## INIT ve START

1. INIT sırasında D-pad sol/sağ ile alan seçin. Yukarı/aşağı tek basışla değeri değiştirir. X alanı sıfırlar. Ayarlar bu çalıştırmaya özeldir.
2. Hedef sırasıyla RED SCORING (varsayılan), RED AUDIENCE, BLUE SCORING veya BLUE AUDIENCE olabilir. SDK 12 küme kimliği metadata adıdır. Coverage değeri görünür küme yüzdesidir.
3. CAMERA (varsayılan) önceki optik merkezi kullanır. ROBOT için eski kamera konumunu, SHOOTER için ayrıca atıcı konumunu girin. Bilinmeyen değerler NaN görünür. Bu alanlarda ilk basış sıfırdan bir adım değiştirir. Sadece ölçülmüş sıfır için X kullanın. Mutlak ayarlar robot merkezine göre ileri/sol cm (0,5 cm adım), arka eksenden saat yönünün tersine pozitif derece (0,25° adım). Robot +X sağ olduğundan sol alanı −X, ileri alanı +Y'dir. Her iki fiziksel konum da bilinmediği için varsayılan olarak devre dışıdır.
4. Range 0 yalnızca yön hizalamasıdır. İstenirse seçilen referanstan yatay hedef mesafesini 50–300 cm arasında 5 cm adımlarla seçin. 40 cm üzerindeki başlangıç hatası iptal sebebidir. Önce yön düzeltilir. Hedef arkada uzaktaysa geri, fazla yakınsa ileri sürülür. Yanal komut yoktur.
5. INIT ölçülerini kontrol edin. START sonrasında CAMERA_WAIT en fazla 6 saniye sürer. Motorlar sıfırda kalır. STREAMING durumunda pozitif FPS ve en az 300 ms boyunca üç farklı güncel kare gerekir. Etiketin bu aşamada görünmesi gerekmez. READY durumuna geçtikten sonra LB, RB ve A'yı bırakın. Ready görününce üçünü basılı tutun. Görüş aşamasında 3 saniye içinde yeni hedef alınmalıdır. Kilit sonrasında kayıp, yanlış kimlik, geçersiz veri veya 100 ms'den eski kare duruşa yol açar. Başarı için ±2,5° ve etkinse ±5 cm içinde, hareketsizken en az 150 ms'ye yayılan üç farklı kararlı kare gerekir. Görüş aşaması en fazla 8 saniye, toplam hareket 29 saniyedir.

## Görüşle dönüş

Hizalama, navigasyondaki IMU dönüş kontrolcüsünü kullanır. İlk düzeltmeden önce en az 80 ms, sonrakilerden önce 150 ms boyunca tutarlı yeni hedef ölçümleri gerekir. Her dönüş en fazla 22° ile sınırlıdır. Kamera hedefin geçildiğini veya ±2,5° içine girildiğini gösterirse motor komutu sıfırlanır. Yeni bir dönüş için en az 250 ms hareketsiz duruş, yeni kareler ve önceki düzeltmeye göre 1° üzerinde hata azalması gerekir. En çok üç dönüşe ve tek yön değişimine izin verilir. Kalıcı sıkışmada işlem iptal edilir.

SAFE-AUTO-003 ile ortak IMU denetleyicisi kalkışta, yük altında ve sürtünme desteğinde 1,0 komuta kadar çıkabilir. Hareket algılanınca kalkış desteği kesilir. Duruş tahmini güç isteğine önceliklidir. Dönüş başına en fazla bir sürtünme desteği 320 ms ile sınırlıdır. Görüş aşamasının toplam süre ve tekerlek hareketi sınırları düzeltmeler arasında sıfırlanmaz.

## Koordinatlar ve gözlem

RobotConfig.Vision tek montaj kaynağıdır. Yeni konum eksi önceki konum robot koordinatlarında (0, −0,12, +0,12) m. Dik, arkaya bakan ve açısı değişmemiş kamera varsayımıyla kamera ekseninde (0, +0,12, +0,12) m olur. Bu farkı INIT ekranına tekrar girmeyin.

VisionPortalVisionIO SDK inç ve derece ölçülerini metre ve radyana çevirir. VisionMount.previousCamera ham konuma farkı bir kez ekler. Önceki referansta yatay menzil hypot(x,y), yön atan2(−x,y), yükseliş atan2(z,menzil) olur. Öteleme yaw değerini değiştirmez. Robot ve atıcı seçenekleri bu sonuçtan düzlemsel dönüşüm kullanır. Yükseliş önceki optik merkeze aittir. Mutlak atıcı yüksekliği çıkarılmaz.

ITOBOT_VISION_CROSS kayıtlarında rawXYZm ve oldXYZm metre, raw, oldRBY ve corrected sırasıyla yatay metre, yön derecesi ve yaw derecesi içerir. rawElevDeg ve oldElevDeg yükseliştir. Sürüş IMU yaw ve dönüş hatası radyan, düz adım hatası tick cinsindedir.

TeleOp ve ShotLock mevcut ham hedef ve kendi doğrulama ayarlarını kullanır. Cross, AutoAlignController'ın yanal düzeltmesini kullanmaz. Eski atış toleransları, kazançları ve yarışma kilitleri bu tanılamadan etkilenmez.

## Kamera ve döngü tanılaması

Cross canlı önizlemeyi kapatır. AprilTag işlemcisi çalışırken ayrı bir işlemci son kare zamanını izler. Navigasyon sırasında algılama listesi okunmaz. Akış kaybı veya 250 ms boyunca güncel kamera karesi alınamaması hareketi durdurur. Hizalamada hedef yaşı sınırı 100 ms, hareket döngüsü aralığı sınırı da 100 ms olarak kalır. Sonuç ve durma nedeni FTC STOP'a kadar ekranda kalır.

ITOBOT_VISION_CROSS kayıtlarında sdk kamera durumu, fps kare hızı, startupMs portal oluşturulmasından, waitMs START'tan itibaren hazır olma süresidir. frameMs işlenen son kare yaşıdır. loopMs iki döngü başlangıcı arasındaki süreyi, peakLoopMs en yüksek aralığı ve tagReadMs algılama listesini okuma süresini gösterir. lb/rb/a/b operatör girişleri, reqL/reqR istenen güç ve left/right çıkışlardır.
