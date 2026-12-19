# ITOBOT: TIMED AUTO — V3

Driver Station’da **ITOBOT: TIMED AUTO → INIT → START** seçilir. B veya FTC STOP tüm motorları durdurur. Kırmızı başlangıç yerleşimi kullanılır. Son iki hat geriye gidildiği için arka alan boş olmalıdır. Arka engel algılama yoktur. V3 henüz robotta denenmedi.

## Rota ve zamanlar

Konumlar inç, yönler derece cinsindendir. START (58.924, 7.7911, 90), P1 (58.7151, 29.1077, 90.5613), POINT 2 (32.6338, 41.4057, 154.755), PARK (10.9649, 97.3269, 111.1808). Bu noktalar süre tahmininin temelidir. V3 sahada mutlak konum ölçmez.

**V3 sütunları tahmindir.** Son sütun eski SAFE AUTO koşularındaki ilk güç örneğinden ilk sıfır örneğine kadar geçen süreyi ve gözlenen en yüksek teker komutunu gösterir. Örnek aralığı yaklaşık 100–130 ms olduğundan gerçek güç geçişleri iki örnek arasında olabilir. Fren süreleri V3’de sıfır güçle geçirilir.

| Faz | Yön ve amaç | V3 teker gücü üst sınırı | V3 hareket + fren (ms) | Eski fiziksel kayıt (ms, tepe) |
|---|---|---:|---:|---|
| DRIVE_P1 | İleri 0,5414676387 m | %64 | 1170 + 450 | A 627–1614, %65 · B 644–1622, %65 |
| REAR_TURN | Sola yaklaşık 180°, hedef −89,4387° | %58 | ≤6000 + 300 | A 4291–10031, %62,6 · B 4599–10488, %66,1 |
| AIM | RED SCORING yönüne sağ veya sol | %55–85 | ≤2200 toplam | C 10630–12033, %41,7 |
| SPINUP | Şasi durur, iki atıcı %90 | %0 | 3000 | V3 zamanlayıcısı |
| FEED | Atıcılar %90, intake ve feeder %100 | %0 | ≤6000 | Kesintisiz komut, parça geçiş süresi ölçülmedi |
| DEPART | Sola, nominal +64,1937°, hedef −25,245° | %60 | ≤3100 + 300 | A 10643–13541, %64,5 |
| DRIVE_P2 | Geri 0,7324168348 m | %63 | 1480 + 450 | A 14200–15593, %65 |
| CORNER | Sağa, nominal −43,5742°, hedef −68,8192° | %60 | ≤2700 + 300 | A 18203–20466, %62,9 |
| PARK | Geri 1,5233059641 m | %60 | 2400 + 450 | A 21116–23360, %65 |
| COMPLETE | Tüm çıkışlar kapalı | %0 | — | A 26023 |

## Kanıt ve hesap

Control Hub üzerinde /sdcard/FIRST/itobot-auto dizinindeki 35 oturum içinde atışsız bir tam park bulundu. Aşağıdaki dosyalar eski yazılıma aittir.

- **A** — `1797712154472-3c441d7d-dafb-474e-8591-16f356920f89.log`, 405ad36. DEPART 10322, P2 13889, CORNER 17873, PARK 20795, COMPLETE 26023 ms. Faz süreleri 3567 + 3984 + 2922 + 5228 = **15701 ms**. Kayıt tamamlanmayı yazılımın konum tahminine göre bildiriyor. Atış denemesi sıfır.
- **B** — `1797716716528-84f02325-70f7-436d-b59c-84f2bbb6eeb1.log`, b2f3e3b. P1 4271 ms, arka dönüş sonu −92,55°. 11315 ms’de yaklaşık 3,11° farkla durdu. TimedRouteTest seçili enkoder ve IMU örneklerini ara değerlerle uygular. V3 bu farkla AIM’e geçer.
- **C** — `1797715550645-fcafed48-5123-4c4d-aa75-283ab8813751.log`, a001628. İlk RED SCORING 10503 ms’de görüldü. İlk dönüşte düzeltilmiş yatay hata yaklaşık 8,27°’den 3,46°’ye indi. Kayıt başarılı atış içermez.

**Düz hatlar.** A kaydında ilk sürüş ve fren sonrasında sırasıyla 644,5, 987,5 ve 2054,75 tik yol görüldü. Hesapta (FL + 2 × FR + RL) / 4 farkının mutlak değeri kullanıldı. Eski ikinci yaklaşma aralıkları 2602–3477, 16452–17321 ve 24327–25504 ms idi. 265 mm / 387,75 tik profiline göre nominal yol yaklaşık 792, 1072 ve 2229 tik. İlk sürüş sürelerine, eksik kısmı hareket halindeki yaklaşık 800–1100 tik/sn ile kapatacak 183, 87 ve 156 ms eklendi. Bunlar tek sürüşe geçiş için yuvarlanmış başlangıç tahminleri. V3’de 460 ms kalkış rampası, son 300 ms’de yarı güce düşüş ve en çok ±0,05 IMU düzeltmesi var. Kayıtta ilk sıfırdan sonra tekerler yaklaşık 400–450 ms daha hareket etti.

**Dönüşler.** A ve B’de ana arka dönüş 5740 ve 5889 ms sürdü. A’da çıkış −92,32°’den −31,16°’ye, köşe −30,50°’den −66,10°’ye ulaştı. Nominal V3 açıları daha büyük olduğu için 2898 ve 2263 ms üzerine pay eklendi. Güç saniyede 1,0 artar ve IMU hedefine yaklaşırken azalır. Hedefe 2,5° kalınca veya süre dolunca fren başlar. Fren sonunda 18°’yi aşan büyük yön hatası sürüşü keser. Hassas düzeltme ve tam enkoder duruşu şartı yoktur.

**V2’den korunan hizalama.** V1’in `1797717813830-60f7d673-00c9-4109-95ce-a5617d5c2e68.log` kaydında %35 güçte yatay hata yaklaşık 5,3° iken 8190 ms’de sol ön tekerin ilerleme kontrolü görevi kesti. V3’de düzeltme gücü ilk komuttan itibaren %55–85 aralığındadır. Hata 7° veya altındaysa 80 ms, daha büyükse 180 ms sonra ilk kontrol çevriminde güç kesilir. Hizalama veya yön değişimi darbeyi erken bitirir. Yeniden hareket veya atış için fren başlangıcından 120 ms sonra çekilmiş yeni kare beklenir. V2 ile fiziksel hizalama tamamlandı.

AIM sırasında teker başına ilerleme şartı yoktur. Kilit alınamazsa 2200 ms sonunda atış atlanır. Sürekli sürüşte üç enkoder ve IMU birlikte hareketsiz kalırsa sıkışma koruması devreye girer. Ani sayaç sıçraması, ters hareket, IMU hatası ve Hub aşırı akım uyarısı görevi keser.

**Atış ve park.** V2’nin `1797718474035-fa20a306-9f43-4e79-a0bd-7ad8f4f8ca3b.log` kaydında atıcılar 7448 ms’de başladı. 7970 ms’de hedef kaybolunca besleme başlamadan durdu. PARK yolculuğu 8862 ms sürdü ve görev 16832 ms’de tamamlandı.

V3 yalnız AIM sırasında kamerayı okur. En çok 100 ms yaşında, ±2,5° içinde RED SCORING hizalaması doğrulanınca sürüş durur. Atıcılar %90 güçle bir kez başlar. 3000 ms sonra intake ve feeder birlikte tam güçte 6000 ms çalışır. Atıcılar bu sırada dönmeye devam eder. Kayıttaki hedef ve açı son doğrulanan kareye aittir. Sonraki kamera kaybı atışı kesmez. Şasi yönü başlangıçtan 3°’den fazla saparsa atış kesilir. Donanım arızası, aşırı akım ve STOP tüm hareketi durdurur.

29 saniyeden 12 saniye PARK için ayrılır. 17000 ms’de atış süresi dolmuş kabul edilir. Park hareketlerinin nominal üst sınırı frenler dahil 11180 ms’dir. Aynı 7448 ms başlangıcıyla ideal çıkış 16448 ms olur. Döngü ve motor yazma gecikmeleri gerçek süreleri etkiler. Dört parçanın da çıktığı henüz fiziksel olarak doğrulanmadı.

Geçmişteki 88cdda6 sürümünün TimedShootAuto ve RobotConfig.TimedAuto kodlarından tek faz zamanlayıcısı ve IMU desteği örnek alındı. Eski 0,8 s geri ve 1,5 s ileri süreleri farklı bir rotaya aitti. V3 mevcut donanım adaptörlerini ve DOWN / RIGHT montajını kullanır. RR motoru sürülür, arızalı kabul edilen RR enkoderi izlemeye katılmaz.
