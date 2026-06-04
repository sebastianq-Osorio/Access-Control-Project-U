#include "AsyncTaskLib.h"
#include <LiquidCrystal.h>
#include <EEPROM.h>
#include <SPI.h>
#include <MFRC522.h>
#include <Servo.h>

Servo lockServo;
#define SERVO_CLOSED   0
#define SERVO_OPEN    90

LiquidCrystal lcd(30, 31, 32, 33, 34, 35);
byte charLock[8]   = {0x0E,0x11,0x11,0x1F,0x1B,0x1B,0x1F,0x00};
byte charUnlock[8] = {0x0E,0x10,0x10,0x1F,0x1B,0x1B,0x1F,0x00};
byte charThermo[8] = {0x04,0x0A,0x0A,0x0A,0x0E,0x1F,0x1F,0x0E};
byte charBell[8]   = {0x04,0x0E,0x0E,0x0E,0x1F,0x00,0x04,0x00};

#define PIN_LED_R     4
#define PIN_LED_G     5
#define PIN_LED_B     6
#define PIN_BUZZER    7
#define PIN_SERVO     13
#define PIN_BTN_BACK  2
#define PIN_RFID_SS  53
#define PIN_RFID_RST 49
#define PIN_TEMP     A0
#define PIN_FIRE     A1
#define PIN_HALL     A2
#define PIN_MIC      A3

#define ROWS 4
#define COLS 4
byte rowPins[ROWS] = {22,23,24,25};
byte colPins[COLS] = {26,27,28,29};
const char KEYS[ROWS][COLS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};

#define EEPROM_VER_ADDR  0
#define EEPROM_VER       0x47
#define EEPROM_CFG_ADDR  2
#define EEPROM_USR_ADDR  20
#define MAX_USERS        10
#define USER_BLOCK       32
#define U_ACTIVE    0
#define U_PASS      1
#define U_UID       7
#define U_HAS_RFID 11
#define U_H_INI    12
#define U_M_INI    13
#define U_H_FIN    14
#define U_M_FIN    15
#define U_MAX_USE  16
#define U_REM_USE  17
#define U_PROFILE  18

#define TEMP_ALARM_THR    28
#define FIRE_THR_DEF     400
#define DOOR_THR_DEF     512
#define MIC_THR_DEF      512
#define BLOQUEO_MS        7000UL
#define ALARMA_AMB_MS     3000UL
#define ALARMA_PUERTAS_MS 4000UL
#define MON_AMB_MS        5000UL
#define MON_PUERTAS_MS    2000UL
#define UNLOCK_MS         3000UL
#define BTN_DEBOUNCE        50

#define MSG_ACCESS_OK_MS   800UL
#define MSG_DENY_MS       1000UL
#define MSG_HORARIO_MS    1200UL
#define MSG_SINUSO_MS     1200UL
#define MSG_CFG_MS        1000UL
#define MSG_GST_MS         800UL
#define MSG_RFID_MS       1200UL
#define MSG_BOOT_MS       1500UL

byte cfg_max_fail   = 3;
byte cfg_unlock_sec = 3;
byte cfg_temp_max   = 36;
byte cfg_temp_min   = 15;
int  cfg_door_thr   = DOOR_THR_DEF;
int  cfg_mic_thr    = MIC_THR_DEF;
int  cfg_fire_thr   = FIRE_THR_DEF;

enum State : byte {
  ST_INICIO=0, ST_CONFIG, ST_BLOQUEO,
  ST_GESTION, ST_ALARMA, ST_MON_AMB, ST_MON_PUERTAS
};
State currentState = ST_INICIO;
State alarmOrigin  = ST_MON_AMB;

enum AlarmReason : byte {
  ALARM_TEMP=0, ALARM_FUEGO, ALARM_PUERTA, ALARM_MICROFONO
};
AlarmReason alarmReason = ALARM_TEMP;

enum PendingAction : byte {
  PA_NONE = 0,
  PA_ACCESS_GO_MON,
  PA_ACCESS_FAIL_BLOQUEO,
  PA_ACCESS_FAIL_INICIO,
  PA_DENY_BLOQUEO,
  PA_DENY_INICIO,
  PA_CFG_BACK_ROOT,
  PA_GST_BACK_ROOT,
  PA_GST_GO_INICIO,
  PA_RFID_BACK_ROOT,
  PA_BOOT_INICIO
};

PendingAction pendingAccess = PA_NONE;
PendingAction pendingDeny   = PA_NONE;
PendingAction pendingCfg    = PA_NONE;
PendingAction pendingGst    = PA_NONE;
PendingAction pendingRfid   = PA_NONE;
PendingAction pendingBoot   = PA_NONE;

byte failCount     = 0;
byte alarmCount    = 0;
byte doorTrigCount = 0;
byte micTrigCount  = 0;

bool  lockOpen      = false;
unsigned long lockOpenTime = 0;
char  inputBuf[7];
byte  inputLen      = 0;
bool  blinkState    = false;
byte  simHour       = 8;
byte  simMin        = 0;
float lastTemp      = 0.0f;
int   lastFire      = 0;
unsigned long blockStartMs = 0;
bool  btnLastState  = HIGH;
unsigned long btnLastMs = 0;

MFRC522 rfid(PIN_RFID_SS, PIN_RFID_RST);

unsigned long kbLastMs   = 0;
#define KB_DEBOUNCE 30UL

#define ML_ROOT  0
#define ML_FIELD 1
#define ML_WAIT  2

byte menuLevel  = ML_ROOT;
byte menuIdx    = 0;
byte menuField  = 0;
byte menuUsrN   = 0;
int  menuValI   = 0;
byte menuAction = 0;

#define CA_ALTA  0
#define CA_BAJA  1
#define CA_CLAVE 2
#define CA_RFID  3
#define CA_VER   4
#define CA_HORA  5
#define CA_GEST  6
#define CA_COUNT 7

#define GA_MAXINT 0
#define GA_TCERR  1
#define GA_TMAX   2
#define GA_TMIN   3
#define GA_PUERTA 4
#define GA_MIC    5
#define GA_LUZ    6
#define GA_SAVE   7
#define GA_COUNT  8

byte altaNum  = 1;
char altaPass[6];
byte altaHini = 0, altaMini = 0;
byte altaHfin = 23, altaMfin = 59;
byte altaUsos = 99;

int   userAddr(byte i);
void  saveConfig();
void  loadConfig();
void  initDefaultConfig();
void  initDefaultUsers();
void  changeState(State next);
void  enterState(State s);
void  exitState(State s);
void  lcdRenderConfig();
void  lcdRenderGestion();
void  lcdShowInicio();
void  lcdShowBloqueo();
void  lcdShowSensors(float t, int fire);
void  lcdShowAlarmOn();
void  lcdShowAlarmOff();
void  lcdShowPuertas(bool dA, bool mA, byte dc, byte mc);
void  lcdShowClaveProgress();
void  lcdShowAccessOK(byte idx);
void  lcdShowAccessDenied();
void  lcdEditPass();
void  lcdClear();
void  lcdPrint(byte row, byte col, const char* txt);
void  setRGB(bool r, bool g, bool b);
void  setBuzzer(bool on);
void  setLock(bool open);
void  grantAccess(byte idx);
void  denyAccess();
void  configMenuKey(char k);
void  gestionMenuKey(char k);
void  checkRFIDAssign();
void  checkButton();
void  cbKeypad();    void cbRFID();         void cbSensors();
void  cbBlinkRed();  void cbBlinkAlarm();   void cbUnlockEnd();
void  cbBlockEnd();  void cbAlarmEnd();     void cbDoors();
void  cbLcdBlock();  void cbLcdAlarma();
void  cbMonAmbTimeout(); void cbMonPuertasTimeout();
void  cbMsgAccess();
void  cbMsgDeny();
void  cbCfgMsg();
void  cbGstMsg();
void  cbRfidMsg();
void  cbBoot();

AsyncTask taskKeypad       (100,            true,  cbKeypad);
AsyncTask taskRFID         (200,            true,  cbRFID);
AsyncTask taskSensors      (1000,           true,  cbSensors);
AsyncTask taskBlinkRed     (500,            true,  cbBlinkRed);
AsyncTask taskBlinkAlarm   (250,            true,  cbBlinkAlarm);
AsyncTask taskUnlock       (UNLOCK_MS,      false, cbUnlockEnd);
AsyncTask taskBlock        (BLOQUEO_MS,     false, cbBlockEnd);
AsyncTask taskAlarm        (ALARMA_AMB_MS,  false, cbAlarmEnd);
AsyncTask taskDoors        (400,            true,  cbDoors);
AsyncTask taskLcdBlock     (1000,           true,  cbLcdBlock);
AsyncTask taskLcdAlarma    (400,            true,  cbLcdAlarma);
AsyncTask taskMonAmbTO     (MON_AMB_MS,     false, cbMonAmbTimeout);
AsyncTask taskMonPuertasTO (MON_PUERTAS_MS, false, cbMonPuertasTimeout);

AsyncTask taskMsgAccess (MSG_ACCESS_OK_MS, false, cbMsgAccess);
AsyncTask taskMsgDeny   (MSG_DENY_MS,      false, cbMsgDeny);
AsyncTask taskCfgMsg    (MSG_CFG_MS,       false, cbCfgMsg);
AsyncTask taskGstMsg    (MSG_GST_MS,       false, cbGstMsg);
AsyncTask taskRfidMsg   (MSG_RFID_MS,      false, cbRfidMsg);
AsyncTask taskBoot      (MSG_BOOT_MS,      false, cbBoot);

/**
 * @brief Calcula la direccion EEPROM de un usuario.
 * @param i Indice del usuario (0 a MAX_USERS-1).
 * @return Direccion base en EEPROM del usuario indicado.
 */
int userAddr(byte i) { return EEPROM_USR_ADDR + (int)i * USER_BLOCK; }

/**
 * @brief Guarda la configuracion actual en EEPROM.
 */
void saveConfig() {
  int a = EEPROM_CFG_ADDR;
  EEPROM.write(a++, cfg_max_fail);
  EEPROM.write(a++, cfg_unlock_sec);
  EEPROM.write(a++, cfg_temp_max);
  EEPROM.write(a++, cfg_temp_min);
  EEPROM.write(a++, highByte(cfg_door_thr));
  EEPROM.write(a++, lowByte(cfg_door_thr));
  EEPROM.write(a++, highByte(cfg_mic_thr));
  EEPROM.write(a++, lowByte(cfg_mic_thr));
  EEPROM.write(a++, highByte(cfg_fire_thr));
  EEPROM.write(a,   lowByte(cfg_fire_thr));
}

/**
 * @brief Carga la configuracion almacenada en EEPROM hacia las variables RAM.
 */
void loadConfig() {
  int a = EEPROM_CFG_ADDR;
  cfg_max_fail   = EEPROM.read(a++);
  cfg_unlock_sec = EEPROM.read(a++);
  cfg_temp_max   = EEPROM.read(a++);
  cfg_temp_min   = EEPROM.read(a++);
  cfg_door_thr   = ((int)EEPROM.read(a++) << 8) | EEPROM.read(a++);
  cfg_mic_thr    = ((int)EEPROM.read(a++) << 8) | EEPROM.read(a++);
  cfg_fire_thr   = ((int)EEPROM.read(a++) << 8) | EEPROM.read(a);
  if (!cfg_max_fail || cfg_max_fail > 9) cfg_max_fail = 3;
}

/**
 * @brief Inicializa la configuracion con valores predeterminados y la guarda en EEPROM.
 */
void initDefaultConfig() {
  cfg_max_fail = 3; cfg_unlock_sec = 3;
  cfg_temp_max = 35; cfg_temp_min = 15;
  cfg_door_thr = DOOR_THR_DEF; cfg_mic_thr = MIC_THR_DEF;
  cfg_fire_thr = FIRE_THR_DEF;
  saveConfig();
}

/**
 * @brief Inicializa el usuario por defecto (usuario 0, clave "1234") en EEPROM.
 */
void initDefaultUsers() {
  int a = userAddr(0);
  EEPROM.write(a+U_ACTIVE, 1);
  EEPROM.write(a+U_PASS+0,'1'); EEPROM.write(a+U_PASS+1,'2');
  EEPROM.write(a+U_PASS+2,'3'); EEPROM.write(a+U_PASS+3,'4');
  EEPROM.write(a+U_PASS+4,'\0');
  EEPROM.write(a+U_HAS_RFID, 0);
  EEPROM.write(a+U_H_INI, 0);  EEPROM.write(a+U_M_INI, 0);
  EEPROM.write(a+U_H_FIN, 23); EEPROM.write(a+U_M_FIN, 59);
  EEPROM.write(a+U_MAX_USE, 99); EEPROM.write(a+U_REM_USE, 99);
  EEPROM.write(a+U_PROFILE, 1);
  for (byte i = 1; i < MAX_USERS; i++) EEPROM.write(userAddr(i)+U_ACTIVE, 0);
}

/**
 * @brief Imprime texto en el LCD rellenando con espacios hasta el final de la fila.
 * @param row Fila del LCD (0 o 1).
 * @param col Columna inicial.
 * @param txt Cadena de texto a mostrar.
 */
void lcdPrint(byte row, byte col, const char* txt) {
  lcd.setCursor(col, row);
  byte w = 0;
  while (*txt && col+w < 16) { lcd.write(*txt++); w++; }
  while (col+w < 16)         { lcd.write(' ');    w++; }
}

/**
 * @brief Limpia ambas filas del LCD con espacios.
 */
void lcdClear() {
  lcdPrint(0, 0, "                ");
  lcdPrint(1, 0, "                ");
}

/**
 * @brief Muestra la pantalla de bienvenida e ingreso de clave en estado INICIO.
 */
void lcdShowInicio() {
  lcd.setCursor(0,0); lcd.write(byte(0));
  lcd.print(F(" BIENVENIDO     "));
  lcdPrint(1, 0, "Clave:_____  A=?");
  lcd.setCursor(6, 1);
  for (byte i=0; i<5; i++) lcd.write(i < inputLen ? '*' : '_');
}

/**
 * @brief Actualiza unicamente el campo de asteriscos de la clave en el LCD.
 */
void lcdShowClaveProgress() {
  lcd.setCursor(6, 1);
  for (byte i=0; i<5; i++) lcd.write(i < inputLen ? '*' : '_');
}

/**
 * @brief Muestra el mensaje de acceso concedido con el numero de usuario.
 * @param idx Indice del usuario autenticado.
 */
void lcdShowAccessOK(byte idx) {
  lcd.setCursor(0,0); lcd.write(byte(1));
  lcd.print(F(" ACCESO OK      "));
  char buf[17]; snprintf(buf, sizeof(buf), "  Usuario #%d    ", idx);
  lcdPrint(1, 0, buf);
}

/**
 * @brief Muestra el mensaje de acceso denegado con el contador de intentos fallidos.
 */
void lcdShowAccessDenied() {
  lcdPrint(0, 0, " !! DENEGADO !! ");
  char buf[17]; snprintf(buf, sizeof(buf), "Intentos: %d / %d  ", failCount, cfg_max_fail);
  lcdPrint(1, 0, buf);
}

/**
 * @brief Muestra la pantalla de sistema bloqueado con el tiempo restante.
 */
void lcdShowBloqueo() {
  lcdPrint(0, 0, " SISTEMA BLOQ.  ");
  long rem = 7L - (long)((millis() - blockStartMs) / 1000UL);
  if (rem < 0) rem = 0;
  char buf[17]; snprintf(buf, sizeof(buf), "  Espere: %2ld s   ", rem);
  lcdPrint(1, 0, buf);
}

/**
 * @brief Muestra los valores actuales de temperatura y nivel de luz/fuego.
 * @param t   Temperatura en grados Celsius.
 * @param fire Valor ADC del sensor de luz/fuego.
 */
void lcdShowSensors(float t, int fire) {
  char tbuf[6]; dtostrf(t, 4, 1, tbuf);
  char buf[17];
  snprintf(buf, sizeof(buf), "%c Temp:%s%cC  ", '\x02', tbuf, '\xDF');
  lcdPrint(0, 0, buf);
  if (fire > cfg_fire_thr) {
    lcdPrint(1, 0, "Luz:ALTA!ALARMA ");
  } else {
    snprintf(buf, sizeof(buf), "Luz:%4d Normal  ", fire);
    lcdPrint(1, 0, buf);
  }
}

/**
 * @brief Muestra la pantalla de alarma activa con la razon de activacion.
 */
void lcdShowAlarmOn() {
  lcd.setCursor(0,0); lcd.write(byte(3));
  lcd.print(F(" !! ALARMA !!   "));
  switch (alarmReason) {
    case ALARM_TEMP:      lcdPrint(1,0,"Temp alta! Evac "); break;
    case ALARM_FUEGO:     lcdPrint(1,0,"FUEGO detectado!"); break;
    case ALARM_PUERTA:    lcdPrint(1,0,"Puerta abierta! "); break;
    case ALARM_MICROFONO: lcdPrint(1,0,"Ruido sospechoso"); break;
  }
}

/**
 * @brief Limpia la pantalla como parte del parpadeo de alarma (estado apagado).
 */
void lcdShowAlarmOff() { lcdClear(); }

/**
 * @brief Muestra el estado del monitor de puertas con contadores de deteccion.
 * @param dA Estado activo del sensor Hall (true = puerta abierta).
 * @param mA Estado activo del microfono (true = ruido detectado).
 * @param dc  Contador acumulado de detecciones de puerta.
 * @param mc  Contador acumulado de detecciones de microfono.
 */
void lcdShowPuertas(bool dA, bool mA, byte dc, byte mc) {
  char buf[17];
  snprintf(buf, sizeof(buf), "P:%d/3    Mic:%d/3", dc, mc);
  lcdPrint(0, 0, buf);
  if (dA)       lcdPrint(1, 0, "Puerta: ABIERTA!");
  else if (mA)  lcdPrint(1, 0, "Ruido:  ALTO!   ");
  else          lcdPrint(1, 0, " Estado:  OK    ");
}

/**
 * @brief Escribe el nombre de una opcion del menu CONFIG en el buffer dado.
 * @param idx Indice de la opcion CONFIG (CA_*).
 * @param buf Buffer destino de al menos 17 bytes.
 */
void cfgName(byte idx, char* buf) {
  switch (idx) {
    case CA_ALTA:  strncpy(buf, "Nuev usuario ", 16); break;
    case CA_BAJA:  strncpy(buf, "Elim usuario ", 16); break;
    case CA_CLAVE: strncpy(buf, "Cambiar clave", 16); break;
    case CA_RFID:  strncpy(buf, "Asignar RFID ", 16); break;
    case CA_VER:   strncpy(buf, "Ver usuarios ", 16); break;
    case CA_HORA:  strncpy(buf, "Ajustar hora ", 16); break;
    case CA_GEST:  strncpy(buf, "Ir a Gestion ", 16); break;
    default:       strncpy(buf, "             ", 16); break;
  }
  buf[16] = '\0';
}

/**
 * @brief Escribe el nombre de una opcion del menu GESTION en el buffer dado.
 * @param idx Indice de la opcion GESTION (GA_*).
 * @param buf Buffer destino de al menos 17 bytes.
 */
void gstName(byte idx, char* buf) {
  switch (idx) {
    case GA_MAXINT: strncpy(buf, "Max intentos ", 16); break;
    case GA_TCERR:  strncpy(buf, "T.cerradura  ", 16); break;
    case GA_TMAX:   strncpy(buf, "Temp maxima  ", 16); break;
    case GA_TMIN:   strncpy(buf, "Temp minima  ", 16); break;
    case GA_PUERTA: strncpy(buf, "Umbr.puerta  ", 16); break;
    case GA_MIC:    strncpy(buf, "Umbr.microfon", 16); break;
    case GA_LUZ:    strncpy(buf, "Umbral luz   ", 16); break;
    case GA_SAVE:   strncpy(buf, "Guardar+Salir", 16); break;
    default:        strncpy(buf, "             ", 16); break;
  }
  buf[16] = '\0';
}

/**
 * @brief Muestra el campo de edicion de clave en el LCD con los digitos actuales.
 */
void lcdEditPass() {
  lcdPrint(0, 0, " Nueva clave    ");
  char buf[17];
  buf[0]='>';  buf[1]=' ';
  for (byte i=0; i<5; i++) {
    buf[2+i*2] = (altaPass[i]>='0' && altaPass[i]<='9') ? altaPass[i] : '_';
    buf[3+i*2] = ' ';
  }
  buf[12] = '\0';
  lcdPrint(1, 0, buf);
}

/**
 * @brief Renderiza la pantalla del menu CONFIG segun el nivel y accion actuales.
 */
void lcdRenderConfig() {
  char nm[17];
  char buf[17];

  if (menuLevel == ML_ROOT) {
    cfgName(menuIdx, nm);
    snprintf(buf, sizeof(buf), ">%d/%d %s", menuIdx+1, CA_COUNT, nm);
    buf[16] = '\0';
    lcdPrint(0, 0, buf);
    lcdPrint(1, 0, "#=sig *=ant A=OK");
    return;
  }
  if (menuLevel == ML_WAIT) {
    lcdPrint(0, 0, "Acerque tarjeta ");
    lcdPrint(1, 0, "  B=cancelar    ");
    return;
  }

  switch (menuAction) {
    case CA_ALTA:
      switch (menuField) {
        case 0:
          snprintf(buf,sizeof(buf),"Num usuario:%d   ",altaNum);
          lcdPrint(0,0,buf); lcdPrint(1,0,"#=+ *=- A=sigui."); break;
        case 1: lcdEditPass(); break;
        case 2:
          snprintf(buf,sizeof(buf),"Hora inicio:%2d  ",altaHini);
          lcdPrint(0,0,buf); lcdPrint(1,0,"#=+ *=- A=sigui."); break;
        case 3:
          snprintf(buf,sizeof(buf),"Min  inicio:%2d  ",altaMini);
          lcdPrint(0,0,buf); lcdPrint(1,0,"#=+ *=- A=sigui."); break;
        case 4:
          snprintf(buf,sizeof(buf),"Hora fin   :%2d  ",altaHfin);
          lcdPrint(0,0,buf); lcdPrint(1,0,"#=+ *=- A=sigui."); break;
        case 5:
          snprintf(buf,sizeof(buf),"Min  fin   :%2d  ",altaMfin);
          lcdPrint(0,0,buf); lcdPrint(1,0,"#=+ *=- A=sigui."); break;
        case 6:
          snprintf(buf,sizeof(buf),"Usos max   :%2d  ",altaUsos);
          lcdPrint(0,0,buf); lcdPrint(1,0,"99=ilim A=Guard."); break;
      }
      break;
    case CA_BAJA:
      snprintf(buf,sizeof(buf),"Baja usr #%d     ",menuUsrN);
      lcdPrint(0,0,buf); lcdPrint(1,0,"A=confirm B=canc"); break;
    case CA_CLAVE:
      if (menuField == 0) {
        snprintf(buf,sizeof(buf),"Cambiar usr #%d  ",menuUsrN);
        lcdPrint(0,0,buf); lcdPrint(1,0,"#=+ *=- A=sigui.");
      } else { lcdEditPass(); }
      break;
    case CA_RFID:
      snprintf(buf,sizeof(buf),"RFID usr  #%d    ",menuUsrN);
      lcdPrint(0,0,buf); lcdPrint(1,0,"A=esperar RFID  "); break;
    case CA_VER: {
      byte shown = 0; int found = -1;
      for (byte i=0; i<MAX_USERS; i++) {
        if (!EEPROM.read(userAddr(i)+U_ACTIVE)) continue;
        if (shown == menuField) { found = i; break; }
        shown++;
      }
      if (found < 0) {
        lcdPrint(0,0,"No hay usuarios "); lcdPrint(1,0,"B=volver        ");
      } else {
        int a = userAddr(found); char p[6];
        for (byte j=0; j<5; j++) p[j]=(char)EEPROM.read(a+U_PASS+j); p[5]='\0';
        snprintf(buf,sizeof(buf),"#%d:%s %02d:%02d-%02d:%02d", found, p,
          EEPROM.read(a+U_H_INI), EEPROM.read(a+U_M_INI),
          EEPROM.read(a+U_H_FIN), EEPROM.read(a+U_M_FIN));
        lcdPrint(0,0,buf);
        snprintf(buf,sizeof(buf),"U:%d/%d%s #/*=nav  ",
          EEPROM.read(a+U_REM_USE), EEPROM.read(a+U_MAX_USE),
          EEPROM.read(a+U_HAS_RFID)?" RF":"   ");
        lcdPrint(1,0,buf);
      }
      break;
    }
    case CA_HORA:
      if (menuField == 0) {
        snprintf(buf,sizeof(buf),"Hora actual:%2d  ",simHour);
        lcdPrint(0,0,buf); lcdPrint(1,0,"#=+ *=- A=sigui.");
      } else {
        snprintf(buf,sizeof(buf),"Min  actual:%2d  ",simMin);
        lcdPrint(0,0,buf); lcdPrint(1,0,"#=+ *=- A=Guard.");
      }
      break;
  }
}

/**
 * @brief Renderiza la pantalla del menu GESTION segun el nivel y opcion actuales.
 */
void lcdRenderGestion() {
  char nm[17]; char buf[17];
  gstName(menuIdx, nm);

  if (menuLevel == ML_ROOT) {
    snprintf(buf, sizeof(buf), ">%d/%d %s", menuIdx+1, GA_COUNT, nm);
    buf[16]='\0'; lcdPrint(0, 0, buf);
    switch (menuIdx) {
      case GA_MAXINT: snprintf(buf,sizeof(buf)," Val:%d     A=edit",cfg_max_fail);   break;
      case GA_TCERR:  snprintf(buf,sizeof(buf)," Val:%d s   A=edit",cfg_unlock_sec); break;
      case GA_TMAX:   snprintf(buf,sizeof(buf)," Val:%dC    A=edit",cfg_temp_max);   break;
      case GA_TMIN:   snprintf(buf,sizeof(buf)," Val:%dC    A=edit",cfg_temp_min);   break;
      case GA_PUERTA: snprintf(buf,sizeof(buf)," Val:%d  A=edit",cfg_door_thr);      break;
      case GA_MIC:    snprintf(buf,sizeof(buf)," Val:%d  A=edit",cfg_mic_thr);       break;
      case GA_LUZ:    snprintf(buf,sizeof(buf)," Val:%d  A=edit",cfg_fire_thr);      break;
      case GA_SAVE:   strncpy(buf," A=guardar+salir",17); break;
    }
    buf[16]='\0'; lcdPrint(1, 0, buf);
    return;
  }
  gstName(menuAction, nm); lcdPrint(0, 0, nm);
  snprintf(buf, sizeof(buf), ">%d  #=+ *=- A=OK", menuValI);
  lcdPrint(1, 0, buf);
}

/**
 * @brief Controla el LED RGB poniendo cada canal en HIGH o LOW.
 * @param r Activa el canal rojo.
 * @param g Activa el canal verde.
 * @param b Activa el canal azul.
 */
void setRGB(bool r, bool g, bool b) {
  digitalWrite(PIN_LED_R, r);
  digitalWrite(PIN_LED_G, g);
  digitalWrite(PIN_LED_B, b);
}

/**
 * @brief Activa o desactiva el buzzer.
 * @param on true para encender, false para apagar.
 */
void setBuzzer(bool on) { digitalWrite(PIN_BUZZER, on); }

/**
 * @brief Mueve el servo de cerradura a la posicion abierta o cerrada.
 * @param open true para abrir (90 grados), false para cerrar (0 grados).
 */
void setLock(bool open) {
  lockOpen = open;
  lockServo.write(open ? SERVO_OPEN : SERVO_CLOSED);
  if (open) lockOpenTime = millis();
  Serial.println(open ? F("[CERR] Abierta (servo 90)") : F("[CERR] Cerrada (servo 0)"));
}

/**
 * @brief Lee el teclado matricial 4x4 sin usar delay(), esperando solo la liberacion de la tecla.
 * @return Caracter de la tecla presionada, o 0 si no hay ninguna.
 */
char readKeypad() {
  for (byte r=0; r<ROWS; r++) {
    digitalWrite(rowPins[r], LOW);
    for (byte c=0; c<COLS; c++) {
      if (digitalRead(colPins[c]) == LOW) {
        while (digitalRead(colPins[c]) == LOW);
        digitalWrite(rowPins[r], HIGH);
        return KEYS[r][c];
      }
    }
    digitalWrite(rowPins[r], HIGH);
  }
  return 0;
}

/**
 * @brief Verifica si la hora actual simulada esta dentro del horario permitido del usuario.
 * @param i Indice del usuario.
 * @return true si el acceso esta dentro del horario, false en caso contrario.
 */
bool checkSchedule(byte i) {
  int a   = userAddr(i);
  int now = simHour*60 + simMin;
  int ini = EEPROM.read(a+U_H_INI)*60 + EEPROM.read(a+U_M_INI);
  int fin = EEPROM.read(a+U_H_FIN)*60 + EEPROM.read(a+U_M_FIN);
  return (now >= ini && now <= fin);
}

/**
 * @brief Busca un usuario activo cuya clave coincida con la cadena dada.
 * @param pass Cadena de clave ingresada (terminada en nulo).
 * @return Indice del usuario encontrado, o -1 si no coincide ninguno.
 */
int authByPass(const char* pass) {
  for (byte i=0; i<MAX_USERS; i++) {
    int a = userAddr(i);
    if (!EEPROM.read(a+U_ACTIVE)) continue;
    char s[6];
    for (byte j=0; j<5; j++) s[j] = (char)EEPROM.read(a+U_PASS+j);
    s[5] = '\0';
    if (strcmp(pass, s) == 0) return i;
  }
  return -1;
}

/**
 * @brief Busca un usuario activo cuyo UID RFID coincida con el arreglo dado.
 * @param uid Arreglo de 4 bytes con el UID leido por el lector RFID.
 * @return Indice del usuario encontrado, o -1 si no coincide ninguno.
 */
int authByRFID(byte uid[4]) {
  for (byte i=0; i<MAX_USERS; i++) {
    int a = userAddr(i);
    if (!EEPROM.read(a+U_ACTIVE))   continue;
    if (!EEPROM.read(a+U_HAS_RFID)) continue;
    bool ok = true;
    for (byte j=0; j<4; j++) if (EEPROM.read(a+U_UID+j) != uid[j]) { ok=false; break; }
    if (ok) return i;
  }
  return -1;
}

/**
 * @brief Procesa el acceso de un usuario autenticado, verificando horario y usos restantes.
 *        Lanza taskMsgAccess con la accion pendiente correspondiente en lugar de usar delay().
 * @param idx Indice del usuario a quien se le concede o deniega el acceso.
 */
void grantAccess(byte idx) {
  int  a   = userAddr(idx);
  byte rem = EEPROM.read(a+U_REM_USE);

  if (!checkSchedule(idx)) {
    lcdPrint(0,0," Fuera horario  "); lcdPrint(1,0,"  Sin acceso    ");
    failCount++;
    pendingAccess = (failCount >= cfg_max_fail) ? PA_ACCESS_FAIL_BLOQUEO
                                                : PA_ACCESS_FAIL_INICIO;
    taskMsgAccess.SetIntervalMillis(MSG_HORARIO_MS);
    taskMsgAccess.Start();
    return;
  }
  if (rem == 0) {
    lcdPrint(0,0," Sin usos rest. "); lcdPrint(1,0," Contacte admin ");
    failCount++;
    pendingAccess = (failCount >= cfg_max_fail) ? PA_ACCESS_FAIL_BLOQUEO
                                                : PA_ACCESS_FAIL_INICIO;
    taskMsgAccess.SetIntervalMillis(MSG_SINUSO_MS);
    taskMsgAccess.Start();
    return;
  }
  if (rem != 99) EEPROM.write(a+U_REM_USE, rem-1);
  failCount = 0;
  setRGB(false,true,false);
  lcdShowAccessOK(idx);
  setLock(true);
  taskUnlock.SetIntervalMillis((unsigned long)cfg_unlock_sec * 1000UL);
  taskUnlock.Start();
  pendingAccess = PA_ACCESS_GO_MON;
  taskMsgAccess.SetIntervalMillis(MSG_ACCESS_OK_MS);
  taskMsgAccess.Start();
}

/**
 * @brief Registra un intento fallido, muestra el mensaje de denegacion y lanza taskMsgDeny.
 */
void denyAccess() {
  failCount++;
  setRGB(true,false,false);
  lcdShowAccessDenied();
  pendingDeny = (failCount >= cfg_max_fail) ? PA_DENY_BLOQUEO : PA_DENY_INICIO;
  taskMsgDeny.SetIntervalMillis(MSG_DENY_MS);
  taskMsgDeny.Start();
}

/**
 * @brief Obtiene el valor actual de un parametro del menu GESTION.
 * @param idx Indice de la opcion GESTION (GA_*).
 * @return Valor entero actual del parametro.
 */
int gstGetVal(byte idx) {
  switch (idx) {
    case GA_MAXINT: return cfg_max_fail;
    case GA_TCERR:  return cfg_unlock_sec;
    case GA_TMAX:   return cfg_temp_max;
    case GA_TMIN:   return cfg_temp_min;
    case GA_PUERTA: return cfg_door_thr;
    case GA_MIC:    return cfg_mic_thr;
    case GA_LUZ:    return cfg_fire_thr;
    default: return 0;
  }
}

/**
 * @brief Devuelve el valor minimo permitido para un parametro del menu GESTION.
 * @param idx Indice de la opcion GESTION (GA_*).
 * @return Valor minimo del parametro.
 */
int gstGetMin(byte idx) {
  switch (idx) {
    case GA_MAXINT: return 1;  case GA_TCERR: return 1;
    case GA_TMAX:   return 20; case GA_TMIN:  return 0;
    default: return 0;
  }
}

/**
 * @brief Devuelve el valor maximo permitido para un parametro del menu GESTION.
 * @param idx Indice de la opcion GESTION (GA_*).
 * @return Valor maximo del parametro.
 */
int gstGetMax(byte idx) {
  switch (idx) {
    case GA_MAXINT: return 9;  case GA_TCERR: return 30;
    case GA_TMAX:   return 50; case GA_TMIN:  return 25;
    default: return 1023;
  }
}

/**
 * @brief Asigna un nuevo valor a un parametro de configuracion del menu GESTION.
 * @param idx Indice de la opcion GESTION (GA_*).
 * @param v   Nuevo valor a asignar.
 */
void gstSetVal(byte idx, int v) {
  switch (idx) {
    case GA_MAXINT: cfg_max_fail   = (byte)v; break;
    case GA_TCERR:  cfg_unlock_sec = (byte)v; break;
    case GA_TMAX:   cfg_temp_max   = (byte)v; break;
    case GA_TMIN:   cfg_temp_min   = (byte)v; break;
    case GA_PUERTA: cfg_door_thr   = v;        break;
    case GA_MIC:    cfg_mic_thr    = v;        break;
    case GA_LUZ:    cfg_fire_thr   = v;        break;
  }
}

/**
 * @brief Procesa una tecla recibida en el menu CONFIG, actualizando el nivel y campos del menu.
 * @param k Caracter de la tecla presionada.
 */
void configMenuKey(char k) {
  char buf[17];

  if (menuLevel == ML_ROOT) {
    if      (k=='#') { menuIdx = (menuIdx+1) % CA_COUNT; lcdRenderConfig(); }
    else if (k=='*') { menuIdx = (menuIdx + CA_COUNT - 1) % CA_COUNT; lcdRenderConfig(); }
    else if (k=='A') {
      menuAction = menuIdx; menuField = 0;
      if (menuAction == CA_GEST) { changeState(ST_GESTION); return; }
      if (menuAction == CA_ALTA) {
        altaNum=1; altaHini=0; altaMini=0; altaHfin=23; altaMfin=59; altaUsos=99;
        memset(altaPass,'_',5); altaPass[5]='\0';
      }
      if (menuAction == CA_BAJA || menuAction == CA_RFID) menuUsrN = 0;
      if (menuAction == CA_CLAVE) { menuUsrN=0; memset(altaPass,'_',5); altaPass[5]='\0'; }
      menuLevel = ML_FIELD;
      lcdRenderConfig();
    }
    return;
  }

  if (menuLevel == ML_WAIT) {
    if (k=='B') { menuLevel=ML_ROOT; lcdRenderConfig(); }
    return;
  }

  switch (menuAction) {

    case CA_ALTA:
      switch (menuField) {
        case 0:
          if      (k=='#') altaNum = (altaNum < 9) ? altaNum+1 : 1;
          else if (k=='*') altaNum = (altaNum > 1) ? altaNum-1 : 9;
          else if (k=='A') menuField = 1;
          else if (k=='B') menuLevel = ML_ROOT;
          break;
        case 1:
          if (k>='0'&&k<='9') {
            byte p=0; while(p<5&&altaPass[p]!='_') p++;
            if (p<5) altaPass[p]=k;
          } else if (k=='B') {
            byte p=4; while(p>0&&altaPass[p]=='_') p--;
            altaPass[p]='_';
          } else if (k=='A') menuField = 2;
          break;
        case 2:
          if      (k=='#') altaHini = (altaHini<23)?altaHini+1:0;
          else if (k=='*') altaHini = (altaHini>0)?altaHini-1:23;
          else if (k=='A') menuField = 3;
          else if (k=='B') menuField = 1;
          break;
        case 3:
          if      (k=='#') altaMini = (altaMini<59)?altaMini+1:0;
          else if (k=='*') altaMini = (altaMini>0)?altaMini-1:59;
          else if (k=='A') menuField = 4;
          else if (k=='B') menuField = 2;
          break;
        case 4:
          if      (k=='#') altaHfin = (altaHfin<23)?altaHfin+1:0;
          else if (k=='*') altaHfin = (altaHfin>0)?altaHfin-1:23;
          else if (k=='A') menuField = 5;
          else if (k=='B') menuField = 3;
          break;
        case 5:
          if      (k=='#') altaMfin = (altaMfin<59)?altaMfin+1:0;
          else if (k=='*') altaMfin = (altaMfin>0)?altaMfin-1:59;
          else if (k=='A') menuField = 6;
          else if (k=='B') menuField = 4;
          break;
        case 6:
          if      (k=='#') altaUsos = (altaUsos<99)?altaUsos+1:1;
          else if (k=='*') altaUsos = (altaUsos>1)?altaUsos-1:99;
          else if (k=='B') { menuField=5; lcdRenderConfig(); return; }
          else if (k=='A') {
            int a = userAddr(altaNum);
            EEPROM.write(a+U_ACTIVE, 1);
            for (byte j=0;j<5;j++)
              EEPROM.write(a+U_PASS+j, (altaPass[j]!='_') ? altaPass[j] : '\0');
            EEPROM.write(a+U_HAS_RFID,0);
            EEPROM.write(a+U_H_INI,altaHini); EEPROM.write(a+U_M_INI,altaMini);
            EEPROM.write(a+U_H_FIN,altaHfin); EEPROM.write(a+U_M_FIN,altaMfin);
            EEPROM.write(a+U_MAX_USE,altaUsos); EEPROM.write(a+U_REM_USE,altaUsos);
            EEPROM.write(a+U_PROFILE,0);
            lcdPrint(0,0," Usuario creado "); lcdPrint(1,0,"                ");
            pendingCfg = PA_CFG_BACK_ROOT;
            taskCfgMsg.SetIntervalMillis(MSG_CFG_MS);
            taskCfgMsg.Start();
            return;
          }
          break;
      }
      lcdRenderConfig();
      break;

    case CA_BAJA:
      if      (k=='#') menuUsrN = (menuUsrN<9)?menuUsrN+1:0;
      else if (k=='*') menuUsrN = (menuUsrN>0)?menuUsrN-1:9;
      else if (k=='A') {
        EEPROM.write(userAddr(menuUsrN)+U_ACTIVE, 0);
        lcdPrint(0,0,"Usuario borrado "); lcdPrint(1,0,"                ");
        pendingCfg = PA_CFG_BACK_ROOT;
        taskCfgMsg.SetIntervalMillis(MSG_CFG_MS);
        taskCfgMsg.Start();
        return;
      }
      else if (k=='B') menuLevel = ML_ROOT;
      lcdRenderConfig(); break;

    case CA_CLAVE:
      if (menuField == 0) {
        if      (k=='#') menuUsrN = (menuUsrN<9)?menuUsrN+1:0;
        else if (k=='*') menuUsrN = (menuUsrN>0)?menuUsrN-1:9;
        else if (k=='A') menuField = 1;
        else if (k=='B') menuLevel = ML_ROOT;
      } else {
        if (k>='0'&&k<='9') {
          byte p=0; while(p<5&&altaPass[p]!='_') p++;
          if (p<5) altaPass[p]=k;
        } else if (k=='B') {
          byte p=4; while(p>0&&altaPass[p]=='_') p--;
          if (altaPass[p]!='_') altaPass[p]='_'; else menuField=0;
        } else if (k=='A') {
          int a = userAddr(menuUsrN);
          for (byte j=0;j<5;j++)
            EEPROM.write(a+U_PASS+j, (altaPass[j]!='_') ? altaPass[j] : '\0');
          lcdPrint(0,0," Clave guardada "); lcdPrint(1,0,"                ");
          pendingCfg = PA_CFG_BACK_ROOT;
          taskCfgMsg.SetIntervalMillis(MSG_CFG_MS);
          taskCfgMsg.Start();
          return;
        }
      }
      lcdRenderConfig(); break;

    case CA_RFID:
      if      (k=='#') menuUsrN = (menuUsrN<9)?menuUsrN+1:0;
      else if (k=='*') menuUsrN = (menuUsrN>0)?menuUsrN-1:9;
      else if (k=='A') menuLevel = ML_WAIT;
      else if (k=='B') menuLevel = ML_ROOT;
      lcdRenderConfig(); break;

    case CA_VER:
      if      (k=='#') menuField++;
      else if (k=='*') { if (menuField>0) menuField--; }
      else if (k=='B') menuLevel = ML_ROOT;
      lcdRenderConfig(); break;

    case CA_HORA:
      if (menuField == 0) {
        if      (k=='#') simHour = (simHour<23)?simHour+1:0;
        else if (k=='*') simHour = (simHour>0)?simHour-1:23;
        else if (k=='A') menuField = 1;
        else if (k=='B') menuLevel = ML_ROOT;
      } else {
        if      (k=='#') simMin = (simMin<59)?simMin+1:0;
        else if (k=='*') simMin = (simMin>0)?simMin-1:59;
        else if (k=='B') menuField = 0;
        else if (k=='A') {
          snprintf(buf,sizeof(buf),"Hora: %02d:%02d      ",simHour,simMin);
          lcdPrint(0,0,buf); lcdPrint(1,0," Guardado!      ");
          pendingCfg = PA_CFG_BACK_ROOT;
          taskCfgMsg.SetIntervalMillis(MSG_CFG_MS);
          taskCfgMsg.Start();
          return;
        }
      }
      lcdRenderConfig(); break;
  }
}

/**
 * @brief Procesa una tecla recibida en el menu GESTION, actualizando parametros de configuracion.
 * @param k Caracter de la tecla presionada.
 */
void gestionMenuKey(char k) {
  char buf[17];

  if (menuLevel == ML_ROOT) {
    if (k=='#') {
      menuIdx = (menuIdx+1) % GA_COUNT;
      lcdRenderGestion();
    }
    else if (k=='*') {
      if (menuIdx == 0) { saveConfig(); changeState(ST_INICIO); return; }
      menuIdx = (menuIdx + GA_COUNT - 1) % GA_COUNT;
      lcdRenderGestion();
    }
    else if (k=='A') {
      if (menuIdx == GA_SAVE) {
        saveConfig();
        lcdPrint(0,0," Config guardada"); lcdPrint(1,0,"  Volviendo...  ");
        pendingGst = PA_GST_GO_INICIO;
        taskGstMsg.SetIntervalMillis(MSG_GST_MS);
        taskGstMsg.Start();
        return;
      }
      menuAction = menuIdx;
      menuValI   = gstGetVal(menuIdx);
      menuLevel  = ML_FIELD;
      lcdRenderGestion();
    }
    else if (k=='B') {
      saveConfig(); changeState(ST_INICIO); return;
    }
    return;
  }

  int mn = gstGetMin(menuAction);
  int mx = gstGetMax(menuAction);
  if      (k=='#') { menuValI=(menuValI<mx)?menuValI+1:mn; lcdRenderGestion(); }
  else if (k=='*') { menuValI=(menuValI>mn)?menuValI-1:mx; lcdRenderGestion(); }
  else if (k=='A') {
    gstSetVal(menuAction, menuValI);
    saveConfig();
    snprintf(buf,sizeof(buf),"Guardado:%d       ",menuValI);
    lcdPrint(0,0,"Guardado!       "); lcdPrint(1,0,buf);
    pendingGst = PA_GST_BACK_ROOT;
    taskGstMsg.SetIntervalMillis(MSG_GST_MS);
    taskGstMsg.Start();
  }
  else if (k=='B') { menuLevel=ML_ROOT; lcdRenderGestion(); }
}

/**
 * @brief Comprueba si hay una tarjeta RFID presente durante la espera de asignacion en CONFIG.
 *        Si se lee una tarjeta valida, guarda el UID en EEPROM y lanza taskRfidMsg.
 */
void checkRFIDAssign() {
  if (currentState != ST_CONFIG || menuLevel != ML_WAIT) return;
  if (!rfid.PICC_IsNewCardPresent()) return;
  if (!rfid.PICC_ReadCardSerial())   return;
  int a = userAddr(menuUsrN);
  for (byte j=0; j<4; j++) EEPROM.write(a+U_UID+j, rfid.uid.uidByte[j]);
  EEPROM.write(a+U_HAS_RFID, 1);
  rfid.PICC_HaltA(); rfid.PCD_StopCrypto1();
  char buf[17]; snprintf(buf,sizeof(buf)," RFID usr #%d OK  ",menuUsrN);
  lcdPrint(0,0,buf); lcdPrint(1,0,"                ");
  pendingRfid = PA_RFID_BACK_ROOT;
  taskRfidMsg.SetIntervalMillis(MSG_RFID_MS);
  taskRfidMsg.Start();
}

/**
 * @brief Callback de taskKeypad. Lee el teclado y despacha la tecla al estado activo.
 */
void cbKeypad() {
  char k = readKeypad();
  if (!k) return;
  if (currentState == ST_INICIO) {
    if (k=='A') {
      inputBuf[inputLen] = '\0';
      int idx = authByPass(inputBuf);
      inputLen = 0; memset(inputBuf, 0, sizeof(inputBuf));
      if (idx >= 0) grantAccess((byte)idx); else denyAccess();
    } else if (k=='B') {
      if (inputLen > 0) { inputLen--; inputBuf[inputLen]='\0'; }
      lcdShowClaveProgress();
    } else if (k=='#') {
      inputLen = 0; memset(inputBuf, 0, sizeof(inputBuf));
      changeState(ST_CONFIG);
    } else if (k>='0' && k<='9' && inputLen < 5) {
      inputBuf[inputLen++] = k;
      lcdShowClaveProgress();
    }
    return;
  }
  if (currentState == ST_CONFIG)  { configMenuKey(k);  return; }
  if (currentState == ST_GESTION) { gestionMenuKey(k); return; }
}

/**
 * @brief Callback de taskRFID. Lee el lector RFID en estado INICIO y autentica al usuario.
 */
void cbRFID() {
  if (currentState == ST_CONFIG) return;
  if (currentState != ST_INICIO) return;
  if (!rfid.PICC_IsNewCardPresent()) return;
  if (!rfid.PICC_ReadCardSerial())   return;
  byte uid[4];
  for (byte i=0; i<4 && i<rfid.uid.size; i++) uid[i] = rfid.uid.uidByte[i];
  rfid.PICC_HaltA(); rfid.PCD_StopCrypto1();
  lcdPrint(0,0," Leyendo tarjeta"); lcdPrint(1,0,"  Por favor...  ");
  int idx = authByRFID(uid);
  if (idx >= 0) grantAccess((byte)idx); else denyAccess();
}

/**
 * @brief Callback de taskSensors. Lee temperatura y fuego en estado MON_AMB y activa alarma si superan umbral.
 */
void cbSensors() {
  if (currentState != ST_MON_AMB) return;
  lastTemp = 46 - analogRead(PIN_TEMP) * 50.0f / 1023.0f;
  lastFire = 1023 - analogRead(PIN_FIRE) ;

  lcdShowSensors(lastTemp, lastFire);
  if (lastFire > cfg_fire_thr) {
    alarmReason=ALARM_FUEGO; alarmOrigin=ST_MON_AMB; changeState(ST_ALARMA); return;
  }
  if (lastTemp > (float)cfg_temp_max) {
    alarmReason=ALARM_TEMP;  alarmOrigin=ST_MON_AMB; changeState(ST_ALARMA);
  }
}

/**
 * @brief Callback de taskBlinkRed. Alterna el LED rojo durante el estado BLOQUEO.
 */
void cbBlinkRed()   { blinkState=!blinkState; setRGB(blinkState,false,false); }

/**
 * @brief Callback de taskBlinkAlarm. Alterna el LED rojo y el buzzer durante el estado ALARMA.
 */
void cbBlinkAlarm() { blinkState=!blinkState; setRGB(blinkState,false,false); setBuzzer(blinkState); }

/**
 * @brief Callback de taskLcdAlarma. Alterna entre mostrar y ocultar la pantalla de alarma.
 */
void cbLcdAlarma()  { blinkState ? lcdShowAlarmOn() : lcdShowAlarmOff(); }

/**
 * @brief Callback de taskLcdBlock. Actualiza la pantalla de bloqueo con el tiempo restante.
 */
void cbLcdBlock()   { lcdShowBloqueo(); }

/**
 * @brief Callback de taskUnlock. Cierra la cerradura y pone el LED en azul al expirar el tiempo de apertura.
 */
void cbUnlockEnd()  { setLock(false); setRGB(false,false,true); }

/**
 * @brief Callback de taskBlock. Resetea el contador de fallos y regresa al estado INICIO al expirar el bloqueo.
 */
void cbBlockEnd()   { failCount=0; changeState(ST_INICIO); }

/**
 * @brief Callback de taskAlarm. Incrementa el contador de alarmas y transiciona al estado de origen o a GESTION.
 */
void cbAlarmEnd() {
  if (currentState != ST_ALARMA) return;
  alarmCount++;
  if (alarmCount >= 3) { changeState(ST_GESTION); return; }
  if (alarmOrigin == ST_MON_AMB) changeState(ST_MON_AMB);
  else                           changeState(ST_MON_PUERTAS);
}

/**
 * @brief Callback de taskDoors. Lee los sensores Hall y microfono, acumula detecciones y activa alarma si se alcanzan 3.
 */
void cbDoors() {
  if (currentState != ST_MON_PUERTAS) return;
  int  door = analogRead(PIN_HALL);
  int  mic  =  analogRead(PIN_MIC);
  bool dA   = (door + 4  > cfg_door_thr   );
  bool mA   = (mic  > cfg_mic_thr);

  Serial.print(F("HALL:"));  Serial.print(door);
  Serial.print(F("/"));      Serial.print(cfg_door_thr);
  Serial.print(dA ? F(" ACTIVO") : F(" ok   "));
  Serial.print(F("  MIC:"));  Serial.print(mic);
  Serial.print(F("/"));       Serial.print(cfg_mic_thr);
  Serial.println(mA ? F(" ACTIVO") : F(" ok"));

  if (dA) doorTrigCount++;
  if (mA) micTrigCount++;
  lcdShowPuertas(dA, mA, doorTrigCount, micTrigCount);
  if (doorTrigCount >= 3) {
    doorTrigCount=0; micTrigCount=0;
    alarmReason=ALARM_PUERTA; alarmOrigin=ST_MON_PUERTAS; changeState(ST_ALARMA); return;
  }
  if (micTrigCount >= 3) {
    doorTrigCount=0; micTrigCount=0;
    alarmReason=ALARM_MICROFONO; alarmOrigin=ST_MON_PUERTAS; changeState(ST_ALARMA);
  }
}

/**
 * @brief Callback de taskMonAmbTO. Transiciona de MON_AMB a MON_PUERTAS al expirar el temporizador.
 */
void cbMonAmbTimeout() {
  if (currentState != ST_MON_AMB) return;
  changeState(ST_MON_PUERTAS);
}

/**
 * @brief Callback de taskMonPuertasTO. Transiciona de MON_PUERTAS a MON_AMB al expirar el temporizador.
 */
void cbMonPuertasTimeout() {
  if (currentState != ST_MON_PUERTAS) return;
  changeState(ST_MON_AMB);
}

/**
 * @brief Callback de taskMsgAccess. Ejecuta la accion pendiente tras el mensaje de acceso mostrado en LCD.
 *        Cubre PA_ACCESS_GO_MON, PA_ACCESS_FAIL_BLOQUEO y PA_ACCESS_FAIL_INICIO.
 */
void cbMsgAccess() {
  PendingAction pa = pendingAccess;
  pendingAccess = PA_NONE;
  switch (pa) {
    case PA_ACCESS_GO_MON:
      changeState(ST_MON_AMB);
      break;
    case PA_ACCESS_FAIL_BLOQUEO:
      changeState(ST_BLOQUEO);
      break;
    case PA_ACCESS_FAIL_INICIO:
      setRGB(false,false,true);
      lcdShowInicio();
      break;
    default: break;
  }
}

/**
 * @brief Callback de taskMsgDeny. Ejecuta la accion pendiente tras el mensaje de denegacion.
 *        Cubre PA_DENY_BLOQUEO y PA_DENY_INICIO.
 */
void cbMsgDeny() {
  PendingAction pa = pendingDeny;
  pendingDeny = PA_NONE;
  switch (pa) {
    case PA_DENY_BLOQUEO:
      changeState(ST_BLOQUEO);
      break;
    case PA_DENY_INICIO:
      setRGB(false,false,true);
      lcdShowInicio();
      break;
    default: break;
  }
}

/**
 * @brief Callback de taskCfgMsg. Ejecuta la accion pendiente tras un mensaje de confirmacion en CONFIG.
 *        Cubre PA_CFG_BACK_ROOT: regresa al nivel raiz del menu y lo renderiza.
 */
void cbCfgMsg() {
  PendingAction pa = pendingCfg;
  pendingCfg = PA_NONE;
  if (pa == PA_CFG_BACK_ROOT) {
    menuLevel = ML_ROOT;
    lcdRenderConfig();
  }
}

/**
 * @brief Callback de taskGstMsg. Ejecuta la accion pendiente tras un mensaje de confirmacion en GESTION.
 *        Cubre PA_GST_GO_INICIO (volver a INICIO) y PA_GST_BACK_ROOT (volver a raiz de GESTION).
 */
void cbGstMsg() {
  PendingAction pa = pendingGst;
  pendingGst = PA_NONE;
  switch (pa) {
    case PA_GST_GO_INICIO:
      changeState(ST_INICIO);
      break;
    case PA_GST_BACK_ROOT:
      menuLevel = ML_ROOT;
      lcdRenderGestion();
      break;
    default: break;
  }
}

/**
 * @brief Callback de taskRfidMsg. Ejecuta la accion pendiente tras mostrar confirmacion de asignacion RFID.
 *        Cubre PA_RFID_BACK_ROOT: regresa al nivel raiz del menu CONFIG.
 */
void cbRfidMsg() {
  PendingAction pa = pendingRfid;
  pendingRfid = PA_NONE;
  if (pa == PA_RFID_BACK_ROOT) {
    menuLevel = ML_ROOT;
    lcdRenderConfig();
  }
}

/**
 * @brief Callback de taskBoot. Finaliza el splash de inicio y transiciona al estado INICIO.
 */
void cbBoot() {
  PendingAction pa = pendingBoot;
  pendingBoot = PA_NONE;
  if (pa == PA_BOOT_INICIO) {
    Serial.println(F("=== SISTEMA LISTO ==="));
    Serial.println(F("Clave: 1234 | A=OK B=borrar #=Config"));
    enterState(ST_INICIO);
  }
}

/**
 * @brief Detiene las tareas asociadas al estado que se abandona y apaga RGB y LCD.
 * @param s Estado que se esta abandonando.
 */
void exitState(State s) {
  switch (s) {
    case ST_INICIO:
      taskKeypad.Stop(); taskRFID.Stop(); break;
    case ST_CONFIG:
      taskKeypad.Stop(); taskRFID.Stop();
      taskCfgMsg.Stop(); taskRfidMsg.Stop(); break;
    case ST_BLOQUEO:
      taskBlinkRed.Stop(); taskBlock.Stop(); taskLcdBlock.Stop(); break;
    case ST_GESTION:
      taskKeypad.Stop(); taskGstMsg.Stop(); break;
    case ST_ALARMA:
      taskBlinkAlarm.Stop(); taskAlarm.Stop(); taskLcdAlarma.Stop();
      taskMonAmbTO.Stop(); taskMonPuertasTO.Stop();
      setBuzzer(false); break;
    case ST_MON_AMB:
      taskSensors.Stop(); taskMonAmbTO.Stop(); break;
    case ST_MON_PUERTAS:
      taskDoors.Stop(); taskMonPuertasTO.Stop(); break;
  }
  setRGB(false,false,false);
  lcdClear();
}

/**
 * @brief Inicializa el hardware, variables y tareas del estado que se entra.
 * @param s Estado al que se ingresa.
 */
void enterState(State s) {
  currentState = s;
  switch (s) {
    case ST_INICIO:
      inputLen=0; memset(inputBuf,0,sizeof(inputBuf));
      failCount=0; alarmCount=0; doorTrigCount=0; micTrigCount=0;
      setRGB(false,false,true);
      lcdShowInicio();
      taskKeypad.Start(); taskRFID.Start();
      break;
    case ST_CONFIG:
      menuLevel=ML_ROOT; menuIdx=0;
      setRGB(false,true,true);
      lcdRenderConfig();
      taskKeypad.Start(); taskRFID.Start();
      break;
    case ST_BLOQUEO:
      blockStartMs=millis(); blinkState=false;
      lcdShowBloqueo();
      taskBlinkRed.Start();
      taskBlock.SetIntervalMillis(BLOQUEO_MS); taskBlock.Start();
      taskLcdBlock.Start();
      break;
    case ST_GESTION:
      menuLevel=ML_ROOT; menuIdx=0;
      setRGB(true,true,false);
      lcdRenderGestion();
      taskKeypad.Start();
      break;
    case ST_ALARMA:
      setLock(false); taskUnlock.Stop();
      blinkState=true; lcdShowAlarmOn();
      taskBlinkAlarm.Start(); taskLcdAlarma.Start();
      taskAlarm.SetIntervalMillis(
        alarmOrigin==ST_MON_AMB ? ALARMA_AMB_MS : ALARMA_PUERTAS_MS);
      taskAlarm.Start();
      break;
    case ST_MON_AMB:
      setRGB(true,false,true);
      lastTemp=analogRead(PIN_TEMP)*50.0f/1023.0f;
      lastFire= 1023 - analogRead(PIN_FIRE);
      lcdShowSensors(lastTemp,lastFire);
      taskSensors.Start();
      taskMonAmbTO.SetIntervalMillis(MON_AMB_MS); taskMonAmbTO.Start();
      break;
    case ST_MON_PUERTAS:
      setRGB(false,true,false);
      lcdShowPuertas(false,false,doorTrigCount,micTrigCount);
      taskDoors.Start();
      taskMonPuertasTO.SetIntervalMillis(MON_PUERTAS_MS); taskMonPuertasTO.Start();
      break;
  }
}

/**
 * @brief Realiza la transicion completa entre dos estados, llamando a exitState y enterState.
 * @param next Estado destino. Si es igual al estado actual, no hace nada.
 */
void changeState(State next) {
  if (next == currentState) return;
  exitState(currentState);
  enterState(next);
}

/**
 * @brief Verifica el boton fisico de retroceso con antirrebote y ejecuta la navegacion de menu correspondiente.
 */
void checkButton() {
  bool raw = digitalRead(PIN_BTN_BACK);
  if (raw == LOW && btnLastState == HIGH) {
    if (millis() - btnLastMs > BTN_DEBOUNCE) {
      btnLastMs = millis();
      if (currentState == ST_CONFIG) {
        if (menuLevel != ML_ROOT) { menuLevel = ML_ROOT; lcdRenderConfig(); }
        else { changeState(ST_INICIO); }
      } else if (currentState == ST_GESTION) {
        if (menuLevel != ML_ROOT) { menuLevel = ML_ROOT; lcdRenderGestion(); }
        else { saveConfig(); changeState(ST_INICIO); }
      }
    }
  }
  btnLastState = raw;
}

/**
 * @brief Inicializa todos los perifericos, carga o inicializa la EEPROM y lanza el splash de arranque.
 */
void setup() {
  Serial.begin(9600);

  lcd.begin(16, 2);
  lcd.createChar(0, charLock);
  lcd.createChar(1, charUnlock);
  lcd.createChar(2, charThermo);
  lcd.createChar(3, charBell);

  pinMode(PIN_LED_R,  OUTPUT);
  pinMode(PIN_LED_G,  OUTPUT);
  pinMode(PIN_LED_B,  OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_BTN_BACK, INPUT_PULLUP);
  setBuzzer(false);
  setRGB(false, false, false);

  lockServo.attach(PIN_SERVO);
  lockServo.write(SERVO_CLOSED);

  for (byte r=0; r<ROWS; r++) { pinMode(rowPins[r],OUTPUT); digitalWrite(rowPins[r],HIGH); }
  for (byte c=0; c<COLS; c++) pinMode(colPins[c], INPUT_PULLUP);

  SPI.begin();
  rfid.PCD_Init();

  if (EEPROM.read(EEPROM_VER_ADDR) != EEPROM_VER) {
    EEPROM.write(EEPROM_VER_ADDR, EEPROM_VER);
    initDefaultConfig();
    initDefaultUsers();
    Serial.println(F("EEPROM inicializada"));
  } else {
    loadConfig();
  }

  lcdPrint(0,0," CONTROL ACCESO ");
  lcdPrint(1,0,"  Iniciando...  ");
  pendingBoot = PA_BOOT_INICIO;
  taskBoot.SetIntervalMillis(MSG_BOOT_MS);
  taskBoot.Start();
}

/**
 * @brief Bucle principal. Llama a Update() en todas las tareas AsyncTask y verifica el boton y el RFID de asignacion.
 */
void loop() {
  taskKeypad.Update();
  taskRFID.Update();
  taskSensors.Update();
  taskBlinkRed.Update();
  taskBlinkAlarm.Update();
  taskUnlock.Update();
  taskBlock.Update();
  taskAlarm.Update();
  taskDoors.Update();
  taskLcdBlock.Update();
  taskLcdAlarma.Update();
  taskMonAmbTO.Update();
  taskMonPuertasTO.Update();

  taskMsgAccess.Update();
  taskMsgDeny.Update();
  taskCfgMsg.Update();
  taskGstMsg.Update();
  taskRfidMsg.Update();
  taskBoot.Update();

  checkButton();
  checkRFIDAssign();
}
