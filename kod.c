#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <windows.h>
#include <winsock.h>
#include <ws2tcpip.h>
#pragma comment(lib,"ws2_32.lib")
//Lidar verilerini depolamak icin alan
struct Lidar{
        //sensorun etrafi taramaya basladigi aci yonu
        float angle_min;
        //her defasinda dondugu aci miktari
        float angle_increment;
        //en son dondugu yon
        float angle_max;
        //sensorun gorebildigi en yakin ve en uzak uzaklik
        float range_min;
        float range_max;
        //her tarama arasinda gecen sure
        float time_increment;
        //tarama boyunca gecen toplam sure
        float scan_time;
        //butun engellerin koordinatlari
        float *ranges;
        //kac tane koordinat oldugu
        int elemanSayisi;
        //range degerlerine karsilik aci degerleri
        float *x_koordinatlari;
        float *y_koordinatlari;
    };

// dogrunun kat sayilarini tutar.
struct KatSayilar{
        double A;
        double B;
        double C;
        int sonuc;
    };

//random secilen degerleri tutar.
struct randomDegerler{
    int sayi1;
    int sayi2;
    };

//rastgele denemelerle bulunacak dogrulari tutacak degiskenler.
struct Dogru{
    double dogruA;
    double dogruB;
    double dogruC;
    int inlierSayisi;

};
//rastgele bulunan dogrular arasindan secilen dogrulari tutar.
struct enIyiDogru{
    double dogru_A;
    double dogru_B;
    double dogru_C;
    int enFazlaInlier;
};

//coklu dogru dongusu icin baska bir degisken
struct basariliDogru{
    double A,B,C;
    int inlierSayisi;
    int* inlierIndexleri;
    float uzunluk;
    double dogru_uzunlugu;
};

//coklu dogru dongusunde belirlenen dogrulari tutacak liste.
struct dogruListesi{
    struct basariliDogru* dogrular;
    int bellekalani;
    int dogrusayisi;

};

//dogrulari listeye eklemek icin fonksiyon
void dogrulariListeyeEkle(struct dogruListesi *liste,struct basariliDogru yenidogru){
    if(liste->dogrusayisi==liste->bellekalani){
        int yeniBellekAlani=(liste->bellekalani==0) ? 5: liste->bellekalani*2;
        //debug-yeni bellek alani
        //printf("YENI BELLEK ALANI:%d\n",yeniBellekAlani);
        struct basariliDogru *yeni=(struct basariliDogru*)realloc(liste->dogrular,yeniBellekAlani*sizeof(struct basariliDogru));
        if (yeni==NULL){
            printf("bellek hatasi");
            return ;
        }
        liste->dogrular=yeni;
        liste->bellekalani=yeniBellekAlani;
        //debug-liste->bellek alani kontrol.
        //printf("liste->bellek alani:%d\n",liste->bellekalani);
    }

    int index=liste->dogrusayisi;
    liste->dogrular[index].A=yenidogru.A;
    liste->dogrular[index].B=yenidogru.B;
    liste->dogrular[index].C=yenidogru.C;
    liste->dogrular[index].inlierSayisi=yenidogru.inlierSayisi;
    //derin kopyalama
    liste->dogrular[index].inlierIndexleri = malloc(yenidogru.inlierSayisi * sizeof(int));
    if (liste->dogrular[index].inlierIndexleri == NULL) {
        printf("Bellek hatasi!\n");
        return;
    }
    for (int i = 0; i < yenidogru.inlierSayisi; i++) {
        liste->dogrular[index].inlierIndexleri[i] = yenidogru.inlierIndexleri[i];
    }

    liste->dogrular[index].dogru_uzunlugu=yenidogru.dogru_uzunlugu;
    liste->dogrusayisi++;
    }
//dogru listesi ve inlierindexleri degiskenini free fonksiyonuyla serbest birakir.
void dogru_listesi_temizleme(struct dogruListesi *liste)
{
    for(int i=0;i<liste->dogrusayisi;i++){
        free(liste->dogrular[i].inlierIndexleri);
    }
    free(liste->dogrular);
    liste->dogrular=NULL;
    liste->dogrusayisi=0;
    liste->bellekalani=0;
}
//ransac ile secilen noktalardan dogru olusturan fonksiyon
struct KatSayilar ikiNoktasiBilinenDogrudenklemi(float* yeniX,float* yeniY,int index,int elemanSayisi,int index2){
        //debug
        //printf("index1:%d,index2:%d",index,index2);
        struct KatSayilar katsayi;
        katsayi.sonuc=0;
        //yanlis index girilmisse fonksiyondan cik.
        if(index<0 || index>=elemanSayisi || index2<0||index2>=elemanSayisi){
            printf("iki noktasi bilinen dogru fonksiyonu icin gecersiz indexler girildi\n");
            return katsayi;
        }
        //verilen indexteki noktalari degiskenlere ata.
        double x1=yeniX[index];
        double y1=yeniY[index];
        double x2=yeniX[index2];
        double y2=yeniY[index2];

        //debug-noktalari kontrol et
        //printf("x1:%lf,x2:%lf,y1:%lf,y2:%lf",x1,x2,y1,y2);

        //iki noktasi bilinen dogru denklemine gore kat sayilari hesapla.
        katsayi.A=y2-y1;
        katsayi.B= x1-x2;
        katsayi.C=(y1*x2)-(x1*y2);

        //debug- kat sayilari kontrol et.
        //printf("A=%.2lf, B=%.2lf, C=%.2lf\n", A, B, C);

        //eger ikisi de sifir olursa mesafeyi bulurken payda 0 cikar hata verir.
        if(katsayi.A==0 && katsayi.B==0){
            //printf("A ve B 0 cikti. dogru tanimli degil.\n");
            return katsayi;
        }
        katsayi.sonuc=1;
        return katsayi;
}
//verilerin secilen dogrulara uzakliklarini hesaplar.
double noktaninDogruyaUzunlugu(struct KatSayilar veri,double x,double y){
        double pay=fabs((veri.A*x)+(veri.B*y)+veri.C);
        //debug
        //printf("pay:%lf",pay);
        double payda=sqrt(pow(veri.A,2)+pow(veri.B,2));
        //debug
        //printf("payda:%lf",payda);
        if (payda==0){
            printf("payda sifir.uzaklik tanimsiz.\n");
            return 0.0;
        }
        double uzaklik=pay/payda;
        //debug
        //printf("mesafe:%lf",uzaklik);
        return uzaklik;
}
//random sayi olusturan fonksiyon.
struct randomDegerler randomSayiUret(int karsilastirmaSayisi,float* yeniX,float* yeniY){
        struct randomDegerler random;
        double min_uzaklik=0.003;
        double mesafe;
        if (karsilastirmaSayisi<=1){
            printf("gecersiz karsilastirma sayisi.random sayi uretilemiyor.");
            random.sayi1=-1;
            random.sayi2=-1;
            return random;
        }
        do{
            random.sayi1=rand()%karsilastirmaSayisi;
            random.sayi2=rand()%karsilastirmaSayisi;

            while (random.sayi1==random.sayi2){
                random.sayi2=rand()%karsilastirmaSayisi;
            }

            double uzaklikx=yeniX[random.sayi1]-yeniX[random.sayi2];
            double uzakliky=yeniY[random.sayi1]-yeniY[random.sayi2];
            mesafe=sqrt(uzaklikx*uzaklikx+uzakliky*uzakliky);

        }while(mesafe<min_uzaklik);

        //debug
        //printf("sayi1:%d,sayi2:%d",sayi1,sayi2);
        //sayilar ayni oldugu surece tekrar uretecek.
        return random;
}
struct basariliDogru RANSAC(float* yeniX,float* yeniY,int gecerliNoktalar,int* kullanilanNoktalar){
    struct basariliDogru sonuc;
    struct basariliDogru basarili_dogru;
    struct enIyiDogru edogru={0};
    struct Dogru dogru={0};
    //algoritmanin kac kere deneyecegini belirler.
    int denemeSayisi=5000;
    //bu mesafeden yakin olanlari inlier olarak alacak.
    double uygunMesafe=0.04;
    if (gecerliNoktalar <= 1) {
        printf("Geçersiz gecerliNoktalar.\n");
        return sonuc;
    }
    //ransac dongusu
    int ransacI=0;
    while(ransacI<denemeSayisi){
        struct randomDegerler randomSayi={0};
        //debug-noktalarin dizi boyutu arasinda gelip gelmedigini kontrol et.
        //printf("%d. deneme secilen noktalar:%d ve %d \n",ransacI+1,randomSayi.sayi1,randomSayi.sayi2);
        do {
            randomSayi.sayi1 = rand() % gecerliNoktalar;
        } while(kullanilanNoktalar[randomSayi.sayi1] == 1);

        do {
            randomSayi.sayi2 = rand() % gecerliNoktalar;
        } while(kullanilanNoktalar[randomSayi.sayi2] == 1 || randomSayi.sayi2 == randomSayi.sayi1);
        struct KatSayilar denklem=ikiNoktasiBilinenDogrudenklemi(yeniX,yeniY,randomSayi.sayi1,gecerliNoktalar,randomSayi.sayi2);
        if (denklem.sonuc!=1){
            ransacI++;
            continue;
        }
        dogru.inlierSayisi = 0;
        double uzaklik[gecerliNoktalar];
        int uzaklikSayisi=0;
        //debug-bulunan dogrunun denklemini kontrol et.
        //printf("%d. deneme dogru kat sayilari:A:%.2lf,B:%.2lf,C:%.2lf \n",ransacI+1,denklem.A,denklem.B,denklem.C);

        for(int k=0;k<gecerliNoktalar;k++){
            if(kullanilanNoktalar[k]==1){
                continue;
            }
            double noktaninUzaklik=noktaninDogruyaUzunlugu(denklem,yeniX[k],yeniY[k]);
            //debug-mesafe fonksiyonun dogru calisiyor mu bak.
            /*if(k%50==0){
                printf("%d. noktanin dogruya uzakligi %lf,%d. denemede \n",k+1,noktaninUzaklik,ransacI+1);

            }*/

            if(noktaninUzaklik<uygunMesafe){
                    uzaklik[uzaklikSayisi++]=noktaninUzaklik;
                    dogru.inlierSayisi++;
            }
            }
            //debug-her deneme icin inlier sayisina bak.
            //printf("%d. deneme inlier sayisi:%d\n",ransacI+1,dogru.inlierSayisi);
            if(dogru.inlierSayisi>edogru.enFazlaInlier){
                if(uzaklikSayisi>1){
                    double toplamUzunluk=0.0;
                    for(int i=0;i<uzaklikSayisi;i++){
                        toplamUzunluk+=uzaklik[i];
                    }
                    double ortalama=toplamUzunluk/uzaklikSayisi;
                    double toplamKare=0.0;
                    for(int i=0;i<uzaklikSayisi;i++){
                        toplamKare+=pow(uzaklik[i]-ortalama,2);
                    }
                }
                edogru.enFazlaInlier=dogru.inlierSayisi;
                edogru.dogru_A = denklem.A;
                edogru.dogru_B = denklem.B;
                edogru.dogru_C = denklem.C;
                //debug-en iyi dogrunun hangisi olduguna bak.
                //printf("en fazla dogru:%d\n",dogru.inlierSayisi);
            }
            ransacI++;
    }

    int* inlierIndexleri = (int*)malloc(edogru.enFazlaInlier * sizeof(int));
    int sayac=0;

    for(int i=0;i<gecerliNoktalar;i++) {
        if(kullanilanNoktalar[i]==1){
                continue;
        }
       struct KatSayilar katsayi={edogru.dogru_A,edogru.dogru_B,edogru.dogru_C,1};
        double uzaklik=noktaninDogruyaUzunlugu(katsayi,yeniX[i],yeniY[i]);

        if(uzaklik < uygunMesafe) {
            inlierIndexleri[sayac]=i;
            sayac++;
        }
    }

    for(int i=0;i<sayac-1;i++) {
    for(int j=i+1;j<sayac;j++) {
        if(inlierIndexleri[i]>inlierIndexleri[j]){
            int temp=inlierIndexleri[i];
            inlierIndexleri[i]=inlierIndexleri[j];
            inlierIndexleri[j]=temp;
        }
    }
}
    float yon_vektoru_X=-edogru.dogru_B;
    float yon_vektoru_Y=edogru.dogru_A;
    float yon_vektoru_uzunlugu=sqrt(yon_vektoru_X*yon_vektoru_X+yon_vektoru_Y*yon_vektoru_Y);
    yon_vektoru_X/=yon_vektoru_uzunlugu;
    yon_vektoru_Y/=yon_vektoru_uzunlugu;

// her noktanin dogru ustundeki iz dusumunu hesapla
float izdusum[sayac];
for(int i=0;i<sayac;i++) {
    int index=inlierIndexleri[i];
    float deltaX=yeniX[index]-yeniX[inlierIndexleri[0]];
    float deltaY=yeniY[index]-yeniY[inlierIndexleri[0]];

    izdusum[i] = deltaX*yon_vektoru_X+deltaY*yon_vektoru_Y;
}

// iz dusumlerine gore sirala
for(int i=0;i<sayac-1;i++){
    for(int j=i+1;j<sayac;j++){
        if(izdusum[i]>izdusum[j]){
            float temp=izdusum[i];
            izdusum[i] =izdusum[j];
            izdusum[j] =temp;
            int tempindex = inlierIndexleri[i];
            inlierIndexleri[i]=inlierIndexleri[j];
            inlierIndexleri[j]=tempindex;
        }
    }
}
    sonuc.inlierIndexleri = inlierIndexleri;
    if(edogru.enFazlaInlier>1){
        double min_x=yeniX[sonuc.inlierIndexleri[0]];
        double min_y=yeniY[sonuc.inlierIndexleri[0]];
        double max_x=yeniX[sonuc.inlierIndexleri[0]];
        double max_y=yeniY[sonuc.inlierIndexleri[0]];
        for(int i=1;i<edogru.enFazlaInlier;i++){
            int index=sonuc.inlierIndexleri[i];
            if(yeniX[index]<min_x){
                min_x=yeniX[index];
            }
            if(yeniX[index]>max_x){
                max_x=yeniX[index];
            }
            if(yeniY[index]<min_y){
                min_y=yeniY[index];
            }
            if(yeniY[index]>max_y){
                max_y=yeniY[index];
            }
        }
        double uzunluk=sqrt(pow(max_x-min_x,2)+pow(max_y-min_y,2));
        sonuc.dogru_uzunlugu=uzunluk;
    }
    else{
        sonuc.dogru_uzunlugu=0.0;
    }

    sonuc.A = edogru.dogru_A;
    sonuc.B = edogru.dogru_B;
    sonuc.C = edogru.dogru_C;
    sonuc.inlierSayisi = edogru.enFazlaInlier;
    return sonuc;
}
struct kesisim{
    float kesisimX;
    float kesisimY;
    int gecerli;
};
struct kesisim kesisimNoktalari(struct dogruListesi *liste,int index1,int index2,float* x_koorinatlari,float* y_koorinatlari){
    struct kesisim Kesisim;
    Kesisim.gecerli=0;
    double A1=liste->dogrular[index1].A;
    double A2=liste->dogrular[index2].A;
    double B2=liste->dogrular[index2].B;
    double B1=liste->dogrular[index1].B;
    double C2=liste->dogrular[index2].C;
    double C1=liste->dogrular[index1].C;
    double determinant=(A1*B2)-(A2*B1);
    if(fabs(determinant) < 1e-6){
        return Kesisim;
    }
    double x=(B1*C2-B2*C1)/determinant;
    double y=(A2*C1-A1*C2)/determinant;
    const double en_uzak_mesafe = 5.0; //
    if (isnan(x)||isnan(y)||fabs(x)>en_uzak_mesafe||fabs(y)>en_uzak_mesafe) {
        return Kesisim;
    }
    int ilkindex1=liste->dogrular[index1].inlierIndexleri[0];
    int sonindex1=liste->dogrular[index1].inlierIndexleri[liste->dogrular[index1].inlierSayisi-1];
    float x1_min=fmin(x_koorinatlari[ilkindex1],x_koorinatlari[sonindex1]);
    float x1_max=fmax(x_koorinatlari[ilkindex1],x_koorinatlari[sonindex1]);
    float y1_min=fmin(y_koorinatlari[ilkindex1],y_koorinatlari[sonindex1]);
    float y1_max=fmax(y_koorinatlari[ilkindex1],y_koorinatlari[sonindex1]);
    int ilkindex2=liste->dogrular[index2].inlierIndexleri[0];
    int sonindex2=liste->dogrular[index2].inlierIndexleri[liste->dogrular[index2].inlierSayisi-1];
    float x2_min= fmin(x_koorinatlari[ilkindex2],x_koorinatlari[sonindex2]);
    float x2_max= fmax(x_koorinatlari[ilkindex2],x_koorinatlari[sonindex2]);
    float y2_min= fmin(y_koorinatlari[ilkindex2],y_koorinatlari[sonindex2]);
    float y2_max= fmax(y_koorinatlari[ilkindex2],y_koorinatlari[sonindex2]);
    float tolerans=0.4;
    float mesafe1 = fabs(A1 * x + B1 * y + C1) / sqrt(A1*A1 + B1*B1);
    float mesafe2 = fabs(A2 * x + B2 * y + C2) / sqrt(A2*A2 + B2*B2);
    if (mesafe1 > tolerans || mesafe2 > tolerans) {
        return Kesisim;
    }
    Kesisim.kesisimX=x;
    Kesisim.kesisimY=y;
    if (x < x1_min - tolerans || x > x1_max + tolerans ||y < y1_min - tolerans || y > y1_max + tolerans ||x < x2_min - tolerans || x > x2_max + tolerans ||y < y2_min - tolerans || y > y2_max + tolerans) {
    return Kesisim;
}
    Kesisim.gecerli=1;
    return Kesisim;
}
struct kesisimListesi{
    float x,y;
    int dogru1;
    int dogru2;
    float aci;
    int gecerli;
    int secilen;
    float mesafe;
};
struct kesisim_listesi{
    struct kesisimListesi* listeler;
    int bellekalani;
    int kesisimsayisi;
};
void kesisimEkle(struct kesisim_listesi* liste,struct kesisimListesi lists){
    if(liste->bellekalani==liste->kesisimsayisi){
        int yenibellekalani=(liste->bellekalani==0)?5:liste->bellekalani*2;
        struct kesisimListesi *yeniDizi=(struct kesisimListesi*)realloc(liste->listeler,yenibellekalani*sizeof(struct kesisimListesi));
        if (yeniDizi==NULL){
            printf("bellek alani acilamadi");
            return;
        }
        liste->listeler=yeniDizi;
        liste->bellekalani=yenibellekalani;
    }
    int index=liste->kesisimsayisi;
    liste->listeler[index]=lists;
    liste->kesisimsayisi++;
}
//dogrular arasi aciyi hesapla.
struct yonVektorleri{
    float v1x;
    float v1y;
    float v2x;
    float v2y;
};
float aciHesaplama(struct kesisim_listesi liste,struct dogruListesi dogruliste,int i,int j){
    struct yonVektorleri yonvektoru;
    float A1=dogruliste.dogrular[i].A;
    float B1=dogruliste.dogrular[i].B;
    float C1=dogruliste.dogrular[i].C;
    float A2=dogruliste.dogrular[j].A;
    float B2=dogruliste.dogrular[j].B;
    float C2=dogruliste.dogrular[j].C;
    yonvektoru.v1x=-B1;
    yonvektoru.v1y=A1;
    yonvektoru.v2x=-B2;
    yonvektoru.v2y=A2;
    float icCarpim=(yonvektoru.v1x*yonvektoru.v2x)+(yonvektoru.v1y*yonvektoru.v2y);
    float vektor1uzunlugu=sqrt(pow(yonvektoru.v1x,2)+pow(yonvektoru.v1y,2));
    float vektor2uzunlugu=sqrt(pow(yonvektoru.v2x,2)+pow(yonvektoru.v2y,2));
    if (vektor1uzunlugu==0.0 || vektor2uzunlugu==0.0){
        return 0.0;
    }
    float aciDegeri=acos(fabs(icCarpim/(vektor1uzunlugu*vektor2uzunlugu)));

    float derece=aciDegeri*180.0/3.14159265;
    if(derece<90.0){
        derece=180-derece;
    }
    return derece;
}
//robot ve dogrular arasindaki mesafeyi hesapla
float mesafeHesapla(struct kesisim_listesi* liste,int i){
    liste->listeler[i].mesafe=sqrt(pow(liste->listeler[i].x,2)+pow(liste->listeler[i].y,2));
    return liste->listeler[i].mesafe;
}
void gnuplot(float* x_koorinatlari,float* y_koorinatlari,int gecerliNoktalar,struct dogruListesi dogru_liste,struct kesisim_listesi kesisimliste){
    const char* komut="\"C:/Program Files/gnuplot/bin/gnuplot.exe\" -persistent";

    FILE* Gnuplot=_popen(komut,"w");
    if (Gnuplot==NULL){
        printf("Gnuplot baslatilamadi.");
        return;
    }

    // Başlık ve eksen ayarları
    fprintf(Gnuplot,"set title 'RANSAC Verileri'\n");
    fprintf(Gnuplot,"set style fill solid\n");
    fprintf(Gnuplot, "set key left top\n");

    for(int i=0;i<dogru_liste.dogrusayisi;i++){
        int ilkindex= dogru_liste.dogrular[i].inlierIndexleri[0];
        int sonindex= dogru_liste.dogrular[i].inlierIndexleri[dogru_liste.dogrular[i].inlierSayisi - 1];
        float x_baslangic= x_koorinatlari[ilkindex];
        float y_baslangic= y_koorinatlari[ilkindex];
        float x_son= x_koorinatlari[sonindex];
        float y_son= y_koorinatlari[sonindex];
        float x_ortasi=(x_baslangic+ x_son) / 2.0;
        float y_ortasi=(y_baslangic + y_son) / 2.0;
        char etiketmetin[100];
        sprintf(etiketmetin, "d%d",i+1);
        fprintf(Gnuplot, "set style textbox opaque fc rgb 'green' border rgb 'black'\n");
        fprintf(Gnuplot, "set label %d '%s' at %f, %f center tc rgb 'black' boxed  offset 0,0.5\n",i+1,etiketmetin,x_ortasi+0.02,y_ortasi+0.02);
    }
    fflush(Gnuplot);

    float robotx=0.0,roboty=0.0;
    for(int i=0;i<kesisimliste.kesisimsayisi;i++){
        if(kesisimliste.listeler[i].aci>60.0){
        float kesisimX=kesisimliste.listeler[i].x;
        float kesisimY=kesisimliste.listeler[i].y;
        float mesafe=kesisimliste.listeler[i].mesafe;
        float etiket_X=(robotx + kesisimX) / 2.0;
        float etiket_Y=(roboty + kesisimY) / 2.0;
        float offset_x = (i % 2 == 0) ? 0.1 : -0.1;
        float offset_y = (i % 3) * 0.15;
        int dogru1=kesisimliste.listeler[i].dogru1;
        int dogru2=kesisimliste.listeler[i].dogru2;
        float aci=kesisimliste.listeler[i].aci;
        int aci_id=dogru_liste.dogrusayisi + kesisimliste.kesisimsayisi + i + 1;
        fprintf(Gnuplot,"set label %d 'Mesafe: %.2f m' at %f, %f center tc rgb 'black' font ',10' boxed offset %f,%f\n",dogru_liste.dogrusayisi + i + 1, mesafe, offset_x, offset_y );
        fprintf(Gnuplot,"set label %d'd%d-d%d:%.f°' at %f, %f center tc rgb 'black' boxed offset -0.8,-0.8\n",aci_id,dogru1+1,dogru2+1,aci,kesisimX,kesisimY);

        }
}
    fprintf(Gnuplot, "plot '-' with points pt 7 ps 0.7 lc rgb 'grey' title 'Tum Noktalar->', '-' with points pt 7 ps 1 lc rgb 'red' title 'Robot->'");
    for(int i=0;i<dogru_liste.dogrusayisi;i++){
        fprintf(Gnuplot,", '-' with lines lw 2 lc rgb 'green' title'%d. dogru %.2lf metre:%d inlier->'",i+1,dogru_liste.dogrular[i].dogru_uzunlugu,dogru_liste.dogrular[i].inlierSayisi);
}

    fprintf(Gnuplot,", '-' with points pt 7 ps 0.7 lc rgb 'blue' title 'inlier-> '");
    for(int i=0;i<kesisimliste.kesisimsayisi;i++){
        if(kesisimliste.listeler[i].aci>60.0){
            fprintf(Gnuplot, ", '-' with lines dashtype 2 lw 2 lc rgb 'red' title 'mesafe cizgisi(%.2f metre)->'",kesisimliste.listeler[i].mesafe);
        }
    }
   fprintf(Gnuplot,", '-' with points pt 7 ps 1.5 lc rgb 'yellow' title 'kesisim noktalari->'");
   fprintf(Gnuplot,"\n");
   fflush(Gnuplot);
    for(int i=0;i<gecerliNoktalar;i++){
        fprintf(Gnuplot,"%f %f\n",x_koorinatlari[i],y_koorinatlari[i]);
    }
    fprintf(Gnuplot,"e\n");
    fflush(Gnuplot);
    fprintf(Gnuplot,"%f %f\n",robotx,roboty);
    fflush(Gnuplot);
    fprintf(Gnuplot,"e\n");
    fflush(Gnuplot);
    for(int i=0;i<dogru_liste.dogrusayisi;i++){
        int ilkindex=dogru_liste.dogrular[i].inlierIndexleri[0];
        int sonindex=dogru_liste.dogrular[i].inlierIndexleri[dogru_liste.dogrular[i].inlierSayisi - 1];
        float x_baslangic=x_koorinatlari[ilkindex];
        float y_baslangic=y_koorinatlari[ilkindex];
        float x_son=x_koorinatlari[sonindex];
        float y_son=y_koorinatlari[sonindex];
        fprintf(Gnuplot, "%f %f\n",x_baslangic,y_baslangic);
        fprintf(Gnuplot, "%f %f\n",x_son,y_son);
        fprintf(Gnuplot, "e\n");
        fflush(Gnuplot);
    }
    for(int i=0;i<dogru_liste.dogrusayisi;i++){
        for (int j = 0; j < dogru_liste.dogrular[i].inlierSayisi; j++){
                float noktaX=x_koorinatlari[dogru_liste.dogrular[i].inlierIndexleri[j]];
                float noktaY=y_koorinatlari[dogru_liste.dogrular[i].inlierIndexleri[j]];
                fprintf(Gnuplot,"%f %f\n",noktaX,noktaY);
        }
        }
    fprintf(Gnuplot,"e\n");
    fflush(Gnuplot);
    for(int i=0;i<kesisimliste.kesisimsayisi;i++){
            if(kesisimliste.listeler[i].aci>60.0){
                float kesisimX=kesisimliste.listeler[i].x;
                float kesisimY=kesisimliste.listeler[i].y;
                float mesafe=kesisimliste.listeler[i].mesafe;
                fprintf(Gnuplot,"%f %f\n",robotx,roboty);
                fprintf(Gnuplot,"%f %f\n",kesisimX,kesisimY);
                fprintf(Gnuplot,"e\n");
                fflush(Gnuplot);
            }
        }
        for(int i=0;i<kesisimliste.kesisimsayisi;i++){
            fprintf(Gnuplot,"%f %f\n",kesisimliste.listeler[i].x,kesisimliste.listeler[i].y);
    }
    fprintf(Gnuplot,"e\n");
            fflush(Gnuplot);
    Sleep(5000);

    // Çıkış
    fprintf(Gnuplot,"exit\n");
    fflush(Gnuplot);
    int kapanmaDurumu=_pclose(Gnuplot);
    if (kapanmaDurumu!=0){
        printf("program hata verdi.\n");
    }
    else{
        printf("basariyla kapandi.\n");
    }
}
void url_host_path_ayir(const char* url,char* host,char* path){
    const char* url_baslangici=strstr(url,"//");
    if(url_baslangici){
        url_baslangici+=2;
    }
    else{
        url_baslangici=url;
    }
    const char* ayrim=strchr(url_baslangici,'/');
    if(ayrim){
        int host_uzunluk=ayrim-url_baslangici;
        strncpy(host,url_baslangici,host_uzunluk);
        host[host_uzunluk]='\0';
        strcpy(path,ayrim);
    }
    else{
        strcpy(host,url_baslangici);
        strcpy(path,"/");
    }
}
char* http_al(const char* url){
    printf("fonksiyon basladi\n");
    char host[256];
    char path[256];
    url_host_path_ayir(url,host,path);
    printf("url ayrildi host:%s,path:%s\n",host,path);
    WSADATA wsa;
    if(WSAStartup(MAKEWORD(2,2),&wsa)!=0){
        printf("WSAStartup hatasi.");
        return NULL;
    }
    printf("WSAstartup basarili.\n");
    SOCKET sock = socket(AF_INET, SOCK_STREAM, 0);
    if(sock == INVALID_SOCKET) {
        printf("Socket olusturulamadi\n");
        WSACleanup();
        return NULL;
    }
    printf("socket olusturuldu.\n");
    //host bilgisini almak icin
    struct hostent *hata = gethostbyname(host);
    if(hata==NULL){
        printf("host bulunamadi.");
        closesocket(sock);
        WSACleanup();
        return NULL;
    }
    printf("host bulundu host:%s\n",host);
    //server ayarlarini yapmak icin
    struct sockaddr_in server;
    server.sin_addr = *((struct in_addr *)hata->h_addr);
    server.sin_family = AF_INET;
    server.sin_port = htons(80);
    //baglanmak icin
    if(connect(sock,(struct sockaddr *)&server,sizeof(server))<0){
        printf("baglanti hatasi.");
        closesocket(sock);
        WSACleanup();
        return NULL;
    }
    printf("baglanti saglandi.\n");
    //http get istegi icin
    char istek[1024];
     sprintf(istek, "GET %s HTTP/1.1\r\nHost: %s\r\nConnection: close\r\n\r\n", path, host);
     if(send(sock, istek, strlen(istek), 0) == SOCKET_ERROR) {
        printf("Gonderim hatasi");
        closesocket(sock);
        WSACleanup();
        return NULL;
    }
    printf("http istegi gonderildi\n");
    size_t yanit_boyutu=100000;
    char* yanit=malloc(yanit_boyutu);
    if(!yanit){
        printf("malloc basarisiz.");
        closesocket(sock);
        WSACleanup();
        return NULL;
    }
    printf("yanit icin malloc basarili.\n");
    int toplam=0;
    int byte;
    while((byte=recv(sock,yanit+toplam,1000,0))> 0) {
        toplam+=byte;
        if(toplam+1000>yanit_boyutu){
            yanit_boyutu*=2;
            char *yeni_boyut=realloc(yanit,yanit_boyutu);
            if(!yeni_boyut){
                printf("realloc basarisiz.\n");
            free(yanit);
            closesocket(sock);
            WSACleanup();
            return NULL;
            }
            yanit=yeni_boyut;
        }
        printf("recv: %d byte, toplam=%d\n", byte, toplam);
    }
    if(byte < 0) {
        printf("recv hatasi.\n");
        free(yanit);
        closesocket(sock);
        WSACleanup();
        return NULL;
    }
    if(toplam >= 1000000) toplam = 999999;
    yanit[toplam]='\0';
    printf("HTTP yaniti alindi, toplam byte=%d\n", toplam);
    closesocket(sock);
    WSACleanup();
    printf("Socket kapatildi, WSA cleanup yapildi.\n");
    if (strncmp(yanit, "HTTP/1.1 200 OK", 15) != 0) {
    printf("HTTP istegi basarisiz veya dosya bulunamadi.\n");
    free(yanit);
    return NULL;
}
    char *body=strstr(yanit,"\r\n\r\n");
    if(body) {
        body += 4;
        printf("HTTP header ayrildi.\n");
        char *sonuc =malloc(strlen(body)+1);
        if(!sonuc) {
            printf("Sonuc icin malloc basarisiz.\n");
            free(yanit);
            return NULL;
        }
        strcpy(sonuc,body);
        free(yanit);
        printf("Body kopyalandi ve fonksiyon donecek.\n");
        return sonuc;
    }
    return yanit;
}
int main()
{
    //dosyanin adresini degiskene ekle
    const char* url[]={"http://abilgisayar.kocaeli.edu.tr/lidar1.toml",
                       "http://abilgisayar.kocaeli.edu.tr/lidar2.toml",
                       "http://abilgisayar.kocaeli.edu.tr/lidar3.toml",
                       "http://abilgisayar.kocaeli.edu.tr/lidar4.toml",
                       "http://abilgisayar.kocaeli.edu.tr/lidar5.toml"};
    int url_secim;
    printf("veriler icin (1-5) arasi bir dosyayi secin:\n");
    scanf("%d",&url_secim);
    if(url_secim<1 || url_secim>5){
        printf("gecersiz giris.");
        return 1;
    }
    char* dosya_oku_lidar1=http_al(url[url_secim-1]);

    if (dosya_oku_lidar1==NULL){
        printf("dosya calismiyor");
        return 1;
    }
    FILE* gecici_dosya = fopen("temp_lidar.txt", "w");
    if (gecici_dosya == NULL) {
        printf("Gecici dosya olusturulamadi\n");
        free(dosya_oku_lidar1);
        return 1;
    }

    // String'i dosyaya yaz
    fputs(dosya_oku_lidar1, gecici_dosya);
    fclose(gecici_dosya);
    free(dosya_oku_lidar1);
    // Dosyayı tekrar okumak için aç
    gecici_dosya = fopen("temp_lidar.txt", "r");
    //rastgele sayi uretmek icin.
    srand(time(NULL));
    int i;
    int karsilastirmaSayisi=0;
    float aciDegeri;
    //ransac algoritmasi icin donecek i degiskeni;
    int ransacI=0;
    int outliersayac = 0;

    //aggregate initilazition(struct icindeki butun degerleri sifirlar pointerlari null yapar cop deger ortadan kalkar)
    struct Lidar lidarVeri={0};
    struct KatSayilar katSayi={0};
    struct dogruListesi dogru_liste={0};
    struct kesisim_listesi kesisimliste={0};
    struct kesisimListesi kesisimListe;
    kesisimListe.secilen=0;

    katSayi.sonuc=0;
    // 2'nin kuvvetleri seklinde secmek daha iyi olur.
    char dizi[1024];
    //dosyanin sonuna gelene kadar bu dongu calisacak
    while(fgets(dizi,sizeof(dizi),gecici_dosya)!=NULL){
        int uzunluk=strlen(dizi);
        // \n ifadesini \0 ile degistir.
        if(uzunluk>0&&dizi[uzunluk-1]=='\n'){
            dizi[uzunluk-1]='\0';
        }
        //debugging
        //printf("calistirilan satir:'%s'\n",dizi);

        //basliklari direkt donguden cikar ki asagidaki 8 tane if-else blogu bos yere donmesin.
        if (dizi[0]=='['){
            continue;
        }

        //dosyadan gerekli degiskenleri al ve esittir karsisindaki float degerlerini strcutta belirlenen degiskenlere ekle.
        if(strstr(dizi,"angle_min")!=NULL){
            //debugging
            //printf("okunan satir: [%s]\n", dizi);
            //%*s demek string kismini oku ama o kismi degiskene kaydetme demek bosluk ve esittirleri atlar %f olan kismi ekler.
            sscanf(dizi, "%*s = %f", &lidarVeri.angle_min);
            //debugging
            //printf("sscanf ile alinan kisim:%f\n",lidarVeri.angle_min);
        }
        else if (strstr(dizi,"angle_increment")!=NULL){
            //debugging
            //printf("okunan satir: [%s]\n", dizi);
            sscanf(dizi,"%*s = %f",&lidarVeri.angle_increment);
            //debugging
            //printf("sscanf ile alinan kisim:%f\n",lidarVeri.angle_increment);
            //sifira bolme hatasini onlemek icin.
            if (lidarVeri.angle_increment==0){
                printf("angle increment degeri 0 olamaz.");
                return 1;
            }
            }
        else if (strstr(dizi,"angle_max")!=NULL){
            //debugging
            //printf("okunan satir: [%s]\n", dizi);
            sscanf(dizi,"%*s = %f",&lidarVeri.angle_max);
            //debugging
            //printf("sscanf ile alinan kisim:%f\n",lidarVeri.angle_max);
            //mantik hatalarini onlemek icin.
            if (lidarVeri.angle_max<=lidarVeri.angle_min){
                printf("angle max degeri angle min degerinden kucuk olamaz.");
                return 1;
            }
        }
        else if (strstr(dizi,"range_min")!=NULL){
            //debugging
            //printf("okunan satir: [%s]\n", dizi);
            sscanf(dizi,"%*s = %f",&lidarVeri.range_min);
            //debugging
            //printf("sscanf ile alinan kisim:%f\n",lidarVeri.range_min);
        }
        else if (strstr(dizi,"range_max")!=NULL){
            //debugging
            //printf("okunan satir: [%s]\n", dizi);
            sscanf(dizi,"%*s = %f",&lidarVeri.range_max);
            //debugging
            //printf("sscanf ile alinan kisim:%f\n",lidarVeri.range_max);
        }
        else if (strstr(dizi,"time_increment")!=NULL){
            //debugging
            //printf("okunan satir: [%s]\n", dizi);
            sscanf(dizi,"%*s = %f",&lidarVeri.time_increment);
            //debugging
            //printf("sscanf ile alinan kisim:%f\n",lidarVeri.time_increment);
        }
        else if (strstr(dizi,"scan_time")!=NULL){
            //debugging
            //printf("okunan satir: [%s]\n", dizi);
            sscanf(dizi,"%*s = %f",&lidarVeri.scan_time);
            //debugging
            //printf("sscanf ile alinan kisim:%f\n",lidarVeri.scan_time);
        }

        else if(strstr(dizi,"ranges")!=NULL && strstr(dizi,"=")!=NULL&&strstr(dizi,"[")!=NULL){
            //debugging
            //printf("if calisti.");
            //ranges dizisinde bulunan eleman sayısını hesapla.
            lidarVeri.elemanSayisi=(lidarVeri.angle_max-lidarVeri.angle_min)/lidarVeri.angle_increment+1;
            //debugging
            //printf("eleman sayisi:%d\n",lidarVeri.elemanSayisi);
            //malloc ile acacagin alan için ne kadar yer lazim onu hesapla.
            //malloc ile dizi için yer ac
            lidarVeri.ranges=(float*)malloc(lidarVeri.elemanSayisi*sizeof(float));
            //malloc ile yer acilip acilmadigini kontrol et.
            if(lidarVeri.ranges==NULL){
                printf("bellekte yer acilamadi");
                return 0;
            }
            i=0;
            //eleman sayisi ile ayni oldugunda gonguyu durdurmak icin kullan.
            karsilastirmaSayisi=0;
            /*diziyi kopyalayacagimiz yeni dizi
            strtok orijinal diziyi bouzyor veriyi korumak icin koyaliyoruz.*/
            char kopyaDizi[1024];
            strcpy(kopyaDizi,dizi);
            //dizi icindeki sayilari virgullerle ayirip struct icindeki diziye ekle.
            char *yeniDizi=strtok(kopyaDizi,"=[] ,\n");
            if(yeniDizi!=NULL && strcmp(yeniDizi,"ranges")==0){
                yeniDizi=strtok(NULL,"= [],\n");
            }
            do{

               while(yeniDizi!=NULL){
                    //dizinin basindaki bosluklari temizle
                    while(*yeniDizi==' '){
                    yeniDizi++;
                    }
                    //dizinin sonundaki bosluklari temizle.
                    int yeniDiziUzunluk=strlen(yeniDizi);
                    while(yeniDiziUzunluk>0 && yeniDizi[yeniDiziUzunluk-1]==' '){
                        yeniDizi[yeniDiziUzunluk-1]='\0';
                        yeniDiziUzunluk--;
                    }
                    if (strspn(yeniDizi,"0123456789.-")==strlen(yeniDizi)){

                            if(i<lidarVeri.elemanSayisi){
                                sscanf(yeniDizi,"%f",&lidarVeri.ranges[i]);
                                //debugging
                                //printf("eklenen range:%f\n",lidarVeri.ranges[i]);
                                i++;
                                }

                            else{
                                int yeniBoyut=lidarVeri.elemanSayisi+100;
                                float *yeniRange=(float*)realloc(lidarVeri.ranges,yeniBoyut*sizeof(float));
                                if (yeniRange==NULL){
                                    printf("realloc basarisiz");
                                }
                                else{
                                    lidarVeri.ranges=yeniRange;
                                    sscanf(yeniDizi,"%f",&lidarVeri.ranges[i]);
                                    i++;
                                    lidarVeri.elemanSayisi=yeniBoyut;
                                }
                            }
                            karsilastirmaSayisi++;


                    }
                    yeniDizi=strtok(NULL,"=[],\n");

               }
               if (strchr(dizi,']')!=NULL){
                break;
               }
               //sonraki satira gecmesini sagla
               if(fgets(dizi,sizeof(dizi),gecici_dosya)!=NULL){
                strcpy(kopyaDizi,dizi);
                yeniDizi=strtok(kopyaDizi,"=[],\n");
               }
               else{
                break;
               }

            }while(1);
            //debugging
            //printf("yeni dizideki eleman sayisi:%d orijinal dizideki eleman sayisi:%d\n",karsilastirmaSayisi,lidarVeri.elemanSayisi);
            }
        }

        // x ve y acilarini depolayabilmek icin yer ac.
        lidarVeri.x_koordinatlari=(float*)malloc(lidarVeri.elemanSayisi*sizeof(float));
        if(lidarVeri.x_koordinatlari==NULL){
                printf("bellekte yer acilamadi");
                return 0;
            }
        lidarVeri.y_koordinatlari=(float*)malloc(lidarVeri.elemanSayisi*sizeof(float));
        if(lidarVeri.y_koordinatlari==NULL){
                printf("bellekte yer acilamadi");
                return 0;
            }
        for (i=0;i<lidarVeri.elemanSayisi;i++){
            //eger dizideki deger nan ise onu nan olarak birak
            if(isnan(lidarVeri.ranges[i])){
                lidarVeri.ranges[i]=NAN;
            }
            // eger range degeri minimum degerinden dusukse bunu nan degerine cevir
            else if(lidarVeri.ranges[i]<lidarVeri.range_min){
                lidarVeri.ranges[i]=NAN;
            }
            //eger range degeri maksimum degerinden buyukse bunu nan degerine cevir
            else if (lidarVeri.ranges[i]>lidarVeri.range_max){
                lidarVeri.ranges[i]=NAN;
            }
            //hangi olcumun hangi yonde oldugunu anlamak icin her range degerinde belli bir acı miktarı dondugunden dolayi bunu i ile carpip min degerine ekle.
            //degerlerin radyan olmasi gerek.
            aciDegeri=lidarVeri.angle_min+(i*lidarVeri.angle_increment);
            // engelin hangi noktada oldugunu anlayabilmek icin trigonometriyle x ve y koordinatlarini bul.
            float x=lidarVeri.ranges[i]*cos(aciDegeri);
            float y=lidarVeri.ranges[i]*sin(aciDegeri);
            //ayri ayri bu koordinatlari depola.
            lidarVeri.x_koordinatlari[i]=x;
            lidarVeri.y_koordinatlari[i]=y;
    }

    //printf("%f",lidarVeri.ranges[0]);
    //nan degerlerinden ayiklanmis yeni dizi olustur.cunku nan degerleri ransac algoritmasini bozuyor.
    int gecerliNoktalar=0;
    for(i=0;i<karsilastirmaSayisi;i++){
        if(!isnan(lidarVeri.x_koordinatlari[i])&&!isnan(lidarVeri.y_koordinatlari[i])){
            gecerliNoktalar++;
        }
    }
    float *yeniX=(float*)malloc(gecerliNoktalar*sizeof(float));
    float *yeniY=(float*)malloc(gecerliNoktalar*sizeof(float));
    int *kullanilanNoktalar=(int*)malloc(gecerliNoktalar*sizeof(int));
    if(yeniX==NULL || yeniY==NULL ||kullanilanNoktalar==NULL){
        printf("bellek hatasi.");
        return 1;
    }
    //en basta hicbiri kullanilmiyor seklinde baslat.
    for(i=0;i<gecerliNoktalar;i++){
        kullanilanNoktalar[i]=0;
    }
    int sayac=0;
    for(i=0;i<karsilastirmaSayisi;i++){
        if(!isnan(lidarVeri.x_koordinatlari[i])&&!isnan(lidarVeri.y_koordinatlari[i])){

            yeniX[sayac]=lidarVeri.x_koordinatlari[i];
            yeniY[sayac]=lidarVeri.y_koordinatlari[i];
            sayac++;
        }
    }
    //debug-gecerli kac nokta olduguna bak.
    //printf("gecerli nokta sayisi:%d",gecerliNoktalar);


    //coklu ransac dongusu
    int denemeSayaci=0;
    int denemeLimiti=200;
    while(1){
        outliersayac=0;
        for(i=0;i<gecerliNoktalar;i++){
            if(kullanilanNoktalar[i]==0){
                    outliersayac++;
            }
        }
        if (outliersayac<=15){
            break;
        }
         struct basariliDogru bulunanDogru = RANSAC(yeniX, yeniY, gecerliNoktalar, kullanilanNoktalar);
         if(bulunanDogru.dogru_uzunlugu > 4.0|| bulunanDogru.inlierSayisi<8){
              if(bulunanDogru.inlierIndexleri != NULL)
            free(bulunanDogru.inlierIndexleri);
        denemeSayaci++;
        if (denemeSayaci >= denemeLimiti) { // çok fazla geçersiz deneme olursa çık
            printf("gecerli dogru bulunamadi.\n");
            break;
        }
        continue;
         }
         denemeSayaci=0;
         dogrulariListeyeEkle(&dogru_liste,bulunanDogru);
        for(i = 0; i < bulunanDogru.inlierSayisi; i++) {
        int index = bulunanDogru.inlierIndexleri[i];
        kullanilanNoktalar[index] = 1;
    }
    printf("bulunan dogrunun kat sayilari:%lf,%lf,%lf\n ",bulunanDogru.A,bulunanDogru.B,bulunanDogru.C);
    printf("bulunan dogrunun inlier sayisi:%d\n",bulunanDogru.inlierSayisi);
    if(bulunanDogru.inlierIndexleri != NULL){
        free(bulunanDogru.inlierIndexleri);
    }
    }

    for(i=0;i<dogru_liste.dogrusayisi;i++){
        for(int j=i+1;j<dogru_liste.dogrusayisi;j++){
            struct kesisim kesisenDogrular=kesisimNoktalari(&dogru_liste,i,j,lidarVeri.x_koordinatlari,lidarVeri.y_koordinatlari);

            if(kesisenDogrular.gecerli==1){
                printf("kesisen noktalar (Dogru %d ve Dogru %d):%f,%f\n",i,j,kesisenDogrular.kesisimX,kesisenDogrular.kesisimY);
                 float aci = aciHesaplama(kesisimliste, dogru_liste, i, j);
                  printf(" aci: %.2f derece ", aci);
                    if(aci >= 60.0) {
                        printf("(60'tan buyuk - mesafe cizilmeli) \n");
                    } else {
                        printf("(60'tan kucuk - mesafe cizilmeyecek) \n");
                    }
                kesisimListe.x=kesisenDogrular.kesisimX;
                kesisimListe.y=kesisenDogrular.kesisimY;
                kesisimListe.dogru1=i;
                kesisimListe.dogru2=j;
                kesisimListe.aci=0.0;
                kesisimListe.gecerli=1;
                kesisimEkle(&kesisimliste,kesisimListe);

            }
            else{
                printf("kesisim yok.\n");
            }
        }

    }
    for(i=0;i<kesisimliste.kesisimsayisi;i++){
        kesisimliste.listeler[i].aci=aciHesaplama(kesisimliste,dogru_liste,kesisimliste.listeler[i].dogru1,kesisimliste.listeler[i].dogru2);
        if(kesisimliste.listeler[i].aci>=60.0){
            kesisimliste.listeler[i].secilen=1;
        }
        if(kesisimliste.listeler[i].secilen==1){
            printf("%d. dogru ile %d. dogru arasinda kalan aci:%lf\n",kesisimliste.listeler[i].dogru1,kesisimliste.listeler[i].dogru2,kesisimliste.listeler[i].aci);
            mesafeHesapla(&kesisimliste,i);
            printf("%d. dogru ile %d. dogrunun kesisim noktasiyla robot arasindaki mesafe %lf\n",kesisimliste.listeler[i].dogru1,kesisimliste.listeler[i].dogru2,kesisimliste.listeler[i].mesafe);
            printf("\n\n");

        }
    }
    gnuplot(yeniX, yeniY, gecerliNoktalar,dogru_liste,kesisimliste);


    fclose(gecici_dosya);

    //bellekte actigin yeri serbest birak.
    free(lidarVeri.ranges);
    free(lidarVeri.x_koordinatlari);
    free(lidarVeri.y_koordinatlari);
    free(yeniX);
    free(yeniY);
    free(kullanilanNoktalar);
    for (int i = 0; i < dogru_liste.dogrusayisi; i++) {
        free(dogru_liste.dogrular[i].inlierIndexleri);
    }
    free(dogru_liste.dogrular);
    free(kesisimliste.listeler);
    dogru_listesi_temizleme(&dogru_liste);
    return 0;
}
