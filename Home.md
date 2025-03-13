- MPPT: Maximum Power Point Tracking
- Code Using Bisection method & Gradient Descent Method
	- Gradient Method
		- 
![image](https://github.com/user-attachments/assets/c0db1398-18b4-47d6-ab5d-5ea1ebd43abb)

	- Bisection Method
		-
![image](https://github.com/user-attachments/assets/0dd39c97-0a2f-4229-b7e9-28d4254a77b7)
	
- 위 두 방법을 사용함으로 인해 최적값에서 조금만 벗어날 시에 큰 변화값을 보이지만 빠른 속도로 다시 최적값을 찾아간다. 
```C
#include <stdio.h>
#include <math.h>

double Vsa, Isa, DV;
int TUpdate;
double Psa;
static int i = 0, k = 0, repeat = 0;
static double Psa_old = 0., Vsa_old = 0., Vref = 16., Duty = 0., B, dP = 0., dV = 0., dI = 0., tol=0.00001;
int n = 1;
static as = 0;

double Verr, Duty_old, Verr_old, Verr_int = 0;
double Ierr, Ierr_int, Ierr_old, Isa_old = 0; Iref = 0.;
double Kpv = 0.0380, Kiv = 0.0380;
double del_V = 0, del_I = 0, Dslope = 0, slope = 0;
double Ts = 0.0001;
double section1 = 0.5, section2=1, section3=10, dPdV_min=0.1;//지금은 section을 수정하는 중이다. 
double Veta = 0;

//double Voc = 23.8;
double Vmin = 0;//Vmp는 Voltage를 줄이는 방향으로 찾는다 
double Vmp2 = 17.0; //Vmp2
double  Vmax = 23.6; //Vmp3
double Vmp1 = (17.0)/2; //Vmp1 = 8.5V
double Vmp3 = (17.0 + 23.6) / 2;//20.3

__declspec(dllexport) void simuser(double t, double dt, double* in, double* out) {

    Vsa = in[0];
    Isa = in[1];
    DV = in[2];
    TUpdate = in[3];
    i = 3 * t / Ts;
 
    if (i % TUpdate == 0) {
        Psa = Vsa * Isa;
        dP = Psa - Psa_old;
        dV = Vsa - Vsa_old;
        dI = Isa - Isa_old;
        //범위를 Vmp가 있는 범위를 찾는 if 문
        if (k == 0) { //범위가 정해지지 않은 경우
            if (repeat == 0) {//처음에만 실행하는 함수
                Vref = Vmp2;
                repeat = 1;
            }
            else if (Vref==Vmp2 && fabs(Verr) <=tol&& repeat==1) {
                    if (dP / dV > 0) {//Vmp가 Vmp2보다 멀리 있는 경우
                        Vref = Vmp3;
                    }
                    else if (dP / dV < 0)//Vmp가 Vmp2보다 가까이 있는 경우
                    {
                        Vref = Vmp1;
                    }
                    else if (dP / dV == 0)
                    {
                        Vref = Vmp2;
                        k = 1;
                        return;
                    }
                    repeat = 2;
                }

            if (fabs(Verr) <= tol && repeat==2) {
                repeat = 3;
                if (Vref == Vmp1) {
                    if (dP / dV > 0) { //Vmp1<Vmp<Vmp2
                        Vref = (Vmp1 + Vmp2) / 2;//12.75V
                        k = 1;
                        return;
                    }
                    else if (dP / dV < 0) //Vmp<Vmp1
                    {
                        Vref = Vmp1 / 2; // 8.5/2=4.25V
                        k = 1;
                        return;
                    }
                    else if (dP / dV == 0) {
                        Vref = Vmp1;//8.5V
                        k = 1;
                        return;
                    }
                }
                
                else if (Vref==Vmp3) {// Vmp2<Vmp<Vmax
                    if(dP/dV<0){
                        Vref = (Vmp2 + Vmp3) / 2; //18.65V
                        k = 1;
                        return;
                    }
                    else if (dP / dV > 0) {
                        Vref = (Vmp3 + Vmax) / 2;//21.95
                        k = 1;
                        return;
                    }
                    else if(dP/dV==0){//Vmax<Vmp
                        Vref = Vmp3;
                        k = 1;
                        return;
                    }
                }
            }
        }

        if (k==1) {
            if (fabs(dP / dV) > section3) {
                Veta = 0.3;
            }
            else if (fabs(dP / dV) > section2) {
                Veta = 0.4;
            }
            else if (fabs(dP / dV) > section1) {
                Veta = 0.8;
            }
            else if (fabs(dP / dV) < section1) {
                Veta = 1;
            }
            Vref += Veta * dP / dV;

            if (Vref > Vmax) {
                Vref = Vmax;
            }

            else if (Vref < 0) {
                Vref = 0;
            }
        }
        Vsa_old=Vsa;
        Isa_old = Isa;
        Psa_old = Psa;
    } 
            Verr = Vsa - Vref;
            Verr_int += Kiv * Verr;
            Duty = Kpv * Verr + Kiv*Verr_int;
        
    if (Duty > 1) {
        Duty = 1;
    }
    else if (Duty < 0) {
        Duty = 0.00001;
    }
    out[0] = Duty;
    out[1] = Verr;
    out[2] = Vref;
    out[3] = Iref;
    out[4] = k;
    as = dP / dV;
    out[5] = repeat;
}


```