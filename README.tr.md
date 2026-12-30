# İki tekerlekli denge robotunda PSO ile PID ayarı

[English](README.md) · [MIT lisansı](LICENSE) · [Kapsam](LICENSING.md) · [Kayıtlı sonuçlar](MATLAB/Results/PSO_V22/all_runs.csv)

Bu çevrimdışı MATLAB ve Simulink çalışması, iki tekerlekli robotun STEP frekansı üreten PID denetleyicisini ayarlar. Model, robotun CAD geometrisini ve kütle tahminlerini kullanır. Üç aramada tekrarlar dahil 7.936 aday değerlendirildi. **Üç aday da dört kısa benzetimi tamamladı. Hiçbiri 20 saniyelik koşuyu veya itme deneyini tamamlayamadı.** PSO kazançları fiziksel robotta sınanmadı.

![MATLAB panelinde kayıtlı +1 derece karşılaştırması](docs/panel.png)

## Kayıtlı sonuçları açma

Kayıtlar Windows üzerinde **MATLAB R2026b** ile üretildi. [SLX modeli](MATLAB/Self_Balancing_Robot_V2.slx) **Simulink R2026b** ile kaydedildi. Aynı sürümü kullanın. Diğer sürümlerde uyumluluk doğrulanmadı. Özel PSO kodu, sayısal çözücü ve panel temel MATLAB ile çalışır. Global Optimization, Optimization, Control System veya Parallel Computing Toolbox gerekmez. Model ve çapraz doğrulama için Simulink gerekir. Klasör açma düğmesi Windows'taki `winopen` işlevini kullanır.

1. Paketin tamamını çıkarın. MATLAB'da Current Folder alanından paketin `MATLAB` klasörünü seçin.
2. Command Window'a `BASLA_PSO_V22` yazın. Panel MAT kayıtlarını ve özet CSV'yi okur. Yeni arama başlatmaz.
3. Arama, senaryo ve görünümü seçin. Varsayılan seçim PSO 2, +1° ve **Açı ve hız komutu**. Turuncu temel PID'yi, mavi PSO adayını gösterir. Noktalı dikey çizgi ilk sınırı belirtir.
4. Seçimi değiştirdikten sonra **MATLAB’a aktar** ile `PSO22` değişkenini yenileyin. Diğer görünümler integral ve net STEP, yapay yön değiştirme ve yakınsamadır. Son ikisi yalnız aramaya bağlıdır.

```matlab
disp(PSO22.G)                 % Kazançlar ve kayıtlı karşılaştırma
disp(PSO22.S)                 % Altı senaryo, iki profil
T = run_simulation(PSO22.config);  % Bellekte yeni MATLAB benzetimi
open_system('Self_Balancing_Robot_V2.slx')
```

**Seçili PSO senaryosunu Simulink’te çalıştır** düğmesi yeni bir benzetim yapar. `PSO22_sim` tablosunu oluşturur ve kayıtlı MATLAB tablosuyla en büyük mutlak farkı gösterir. Çalıştırıcı, seçilen ayarları [SimulationInput](https://www.mathworks.com/help/simulink/slref/simulink.simulationinput.html) üzerinden `BC` olarak modele aktarır. Modelin kendi Run düğmesi kayıtlı yapılandırmayı kullanır. Bu yapılandırma panel seçiminden farklı olabilir.

## Mekanik model ve fiziksel parametreler

Düzlemsel modelde rijit gövde, simetrik tekerler, düz zemin ve kaymadan yuvarlanma varsayılır. Öne eğim pozitiftir. Durum vektörü SI birimlerinde `[x, v, θ, ω]` biçimindedir. Kütle merkezinin ileri ve yukarı ofsetleri `d, h` ile `X = d cos θ + h sin θ` ve `Z = h cos θ − d sin θ` hesaplanır. [Mekanik model](MATLAB/derive_robot_model.m) yatay ve açısal ivmeyi birlikte çözer. Toplam mil torku τ, tekerleri sürerken gövdeye ters yönde moment uygular.

```text
M11 = mt + (Jw + G² Jr)/r²
M12 = M21 = m Z + Jr G(1−G)/r
M22 = Jb + m(d²+h²) − Jr + Jr(1−G)²
R = bv v + F0 tanh(v/vs)       B = ba(v/r − ω)
M [ẍ, θ̈]ᵀ = [m X ω² − R − B/r, m g X + B]ᵀ
            + G [1/r, −1]ᵀ τ + [F, 0.35 F cos θ]ᵀ
```

| Parametre | Model değeri | Dayanak |
|---|---:|---|
| Gövde m / toplam mt | 18,84839 / 21,61839 kg | Sabit batarya tablası dahil düzeltilmiş CAD |
| Teker kütlesi / yarıçap r | 1,385 kg/adet / 0,100 m | Tartım ve geometri |
| Yükseklik h / ileri ofset d | 0,135101 m / yaklaşık 0 | Mil merkezine göre CAD |
| Gövde pitch ataleti Jb | 0,869185 kg m² | Kütle merkezinde, rotorlar kilitli CAD tahmini |
| İki teker Jw / iki rotor Jr | 0,01271355 / 0,0009 kg m² | Geometri ve pilot tahminler |
| Tahrik oranı G / devir başına darbe N | 1 / 1600 | Doğrudan tahrik kabulü ve bildirilen ayar |
| Yuvarlanma bv, F0, vs / yatak ba | 1,5 N s/m, 0,18 N, 0,04 m/s / 0,012 N m s/rad | Pilot tahminler |
| Motor tork ölçeği / köşe hızı / gecikme | 3,2 N m/motor / 12 rad/s / 2 ms | Pilot tahminler |

[Parametre defteri](MATLAB/robot_parameters.csv) kaynak ve belirsizlik bilgilerini içerir. [robot_parameters.m](MATLAB/robot_parameters.m) önce `value_SI` alanını, boşsa `pilot_SI` değerini kullanır. Yaklaşık toplam tartım 21,25 kg. Model düzeltilmiş CAD kütlesini kullanır. Motor torku, sürtünme, sensör konumu ve gecikme değerleri belirsizlik taşır.

![SLX bağlantılarından çizilen sinyal akışı](docs/block-diagram.png)

[v2_stage.m](MATLAB/v2_stage.m) mekanik durumu 0,5 ms adımla RK4 yöntemiyle ilerletir. Motor modeli alan açısını mikrostep ızgarasına yuvarlar, birinci dereceden gecikme uygular ve torku hıza bağlı sınırlar. Faz farkı π/2'ye ulaştığında risk işareti oluşur. [robot_v2_sfun.m](MATLAB/robot_v2_sfun.m) aynı aşamaları Simulink'e bağlar. Şema SLX bağlantılarından çizildi. Data Logging, sinyalleri Goto/From bloklarıyla alır.

## PID ve parametre değişiklikleri

200 Hz denetim döngüsünde tamamlayıcı filtre ivmeölçer açısını ve jiroskop hızını birleştirir. Hata, kestirilen eğimden referans çıkarılarak derece cinsinden hesaplanır. [speed_pid22.m](MATLAB/speed_pid22.m) içinde `P = Kp e`, `D = Kd ωfiltreli` ve I birikimi için `Ki e Δt` kullanılır. İntegral sınırlanır. Doygunluğu veya rampa sınırlamasını artıran güncellemeler engellenir. Nötr bölgede integral ve hedef sıfırlanır. Toplam ±1200 Hz, rampa 3000 Hz/s ile sınırlıdır. Normal çevrim başına en fazla 15 Hz değişim olur. Model 6° ve 320 net STEP sınırlarını denetler.

Kazanç sırası `[Kp, Ki, Kd, Icap, Dms]` ve birimler sırasıyla Hz/°, Hz/(° s), Hz s/°, Hz ve ms. Aşağıda Kp değiştiriliyor. MATLAB komutlarında ondalık ayırıcı noktadır.

```matlab
addpath('PSO_V22')
c = pso22_case('arti1',[10 777 2 223 97]);
c.p.bRoll = 1.8;          % İsteğe bağlı duyarlılık deneyi, N s/m
T = run_simulation(c);
plot(T.t,rad2deg(T.theta-T.reference))
```

Kalıcı değişiklikler için parametre defterinin ayrı bir kopyasını düzenleyin. Kütle, kütle merkezi ve atalet değerlerini birlikte tutarlı güncelleyin. PSO maliyet hesabı özgün sınırları ve nominal koşulları varsayar. Kayıtlı tablolar ilk yapılandırmaya aittir.

## PSO algoritması ve amaç fonksiyonu

[pso22_run.m](MATLAB/PSO_V22/pso22_run.m) parçacıkları kişisel ve küresel en iyi konumlar yardımıyla [0,1] aralığında hareket ettirir. Atalet katsayısı 0,85'ten 0,40'a düşer. Bilişsel ve sosyal ağırlıklar 1,55 ve 1,65, hız sınırı ±0,22. İlk aramada Kp aralığı [20,360], diğerlerinde [5,360]. Diğer aralıklar [0,1000], [0,25], [0,300] ve [0,100]. Yuvarlama adımları 1, 1, 0,1, 1 ve 1.

[pso22_cost.m](MATLAB/PSO_V22/pso22_cost.m) +0,2°, +0,5° ve +1° başlangıçları için vektörleştirilmiş nominal modeli kullanır. Her koşulda modelin gövde açısı derece cinsinden ve komut davranışı birlikte puanlanır.

```text
R = 4 RMS + 1,5 aşım + sonBantİhlali/T + ort(|f|)/300
    + ort(|Δf|)/15 + 2 doygunlukOranı + 4 tersKomutOranı
    + 0,5 H + 25 fazRiski + 100 erkenKesme + 50 (T−bitişZamanı)/T
H = min(1, mutlakNetSTEPTepe/320)
J = ort(R) + 0,5 max(R) + λ min(gecikmeSaniye,1)
```

Son bant ihlali ±0,25° eşiğine göre belirlenir. Doygunluk hız veya rampa sınırlamasını kapsar. Ters komut, P+D büyüklüğü en az 50 Hz iken komutun zıt yönde olmasıdır. İkinci ve üçüncü aramada R'ye `6 H²` eklenir. Yön gecikmesi ağırlıkları λ sırasıyla 0, 8 ve 60. J değerlerini yalnız aynı aramada karşılaştırın. [Yapay yön deneyi](MATLAB/PSO_V22/pso22_turn.m) açının sıfır geçişinden sürekli negatif komuta kadar geçen süreyi ölçer.

![PSO 2 yakınsama kaydı](docs/convergence.png)

### Ayrı bir kopyada optimizasyonu yeniden çalıştırma

Bu komutlar **kayıtlı sonuçların üzerine yazar**. Önce paketin tamamını depo dışına kopyalayın ve kopyanın `MATLAB` klasörüne geçin. Arama geçmişi ve MAT kayıtlarını, doğrulama zaman serilerini ve özetleri yazar. Rapor üç aramayı günceller. Yalnız MATLAB doğrulaması için `true` yerine `false` kullanırsanız Simulink farkı NaN olur.

```matlab
addpath('PSO_V22')
for stage = 1:3
    pso22_run(2216 + stage, stage - 1);
    pso22_check(true, stage);
end
pso22_report();
```

## Kayıtlı sonuçlar ve sınırlar

| Arama | Tohum | Parçacık × tur | Arama ufku | Kp / Ki / Kd / Icap / Dms | +1° uzun ilk sınır | İtme ilk sınır |
|---|---:|---:|---:|---|---:|---:|
| 1 | 2217 | 64 × 28 | 5 s | 20 / 734 / 0,2 / 276 / 96 | 8,960 s | 1,230 s |
| 2 | 2218 | 80 × 32 | 12 s | 6 / 777 / 2 / 223 / 97 | 16,265 s | 1,095 s |
| 3 | 2219 | 112 × 32 | 20 s | 5 / 765 / 2,2 / 170 / 94 | 12,800 s | 1,025 s |

[Doğrulama](MATLAB/PSO_V22/pso22_check.m) tam çözücüyle dört kısa başlangıcı (+0,2°, +0,5°, ±1°) 5 saniye, +1° uzun koşuyu 20 saniye ve 0,40–0,52 s arasında milin 0,35 m üstünden uygulanan 8 N itmeyi değerlendirir. Uzun koşular STEP, itmeler açı sınırına ulaştı. Hızlandırılmış arama ile tam çözücü ayrışabilir. PSO 3 aramada 20 saniyeyi tamamladı, doğrulamada 12,8 saniyede STEP sınırına ulaştı.

+1° koşusunda temel PID `[200 80 20 60 0]` 0,725 s'de 6° sınırına geldi. **Ortak ilk 0,725 saniyede** RMS 2,577°'den 0,813°'ye düştü. PSO 2'nin kendi 5 saniyelik RMS değeri 0,658°. ±0,25° bandına kalıcı yerleşme sağlanmadı. Üç aramada her iki profil için +1° kısa koşunun kayıtlı MATLAB–Simulink en büyük mutlak farkı sıfırdı. Bu sonuç iki çözücünün uyumunu gösterir.

![Uzun koşuda integral ve net STEP](docs/long-run.png)

PSO 2 uzun koşusunda ilk sınır 16,265 s, son kayıt 16,985 s. İlk sınır için `active_s`, son örnek için `end_s` sütununu okuyun. STEP ve Hz motor komutlarıdır. Fiziksel teker yolu, mil hızı ve kayma ölçümü yapılmadı. Temel PID ile saha gözlemleri PSO kazançlarının fiziksel başarısını doğrulamaz.

## Kaynak dosyaları

- [Results](MATLAB/Results/PSO_V22/) altında ilk arama `ilk_arama`, ikinci `ikinci_arama`, üçüncü ana klasördedir. Her `comparison.mat` 12 zaman serisini içerir. CSV özetleri ve ikinci aramanın seçili serileri ayrıca bulunur.
- [MATLAB](MATLAB/) ortak model, denetleyici ve SLX dosyalarının tek kopyasını içerir. ESP32 V2.2 `Firmware.cpp` içindeki `balanceStep` aynı PID mantığını C++ ile uygular ve fiziksel darbe sayaçlarını kullanır. Çalıştırmak için firmware gerekmez.
- [PSO_V22](MATLAB/PSO_V22/) arama, doğrulama ve panel kodlarını içerir. Saha verisine bağlı ders demosu, ham telemetri, V2.3 DRIVE, önbellek ve ders belgeleri paket dışında tutuldu.


## Lisans

Özgün kod, Simulink modeli ve dokümantasyon [MIT lisansı](LICENSE) kapsamındadır. Veri ve görsellerin kapsamı [lisans açıklamasında](LICENSING.md) belirtilmiştir.
