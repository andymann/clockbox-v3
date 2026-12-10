/*
  ClockBox v3 — MIDI clock firmware
  https://socialmidi.com | https://github.com/Andymann/clockbox-v3
*/

#include <light_CD74HC4067.h>
#include "TapTempo.h"  // Note the quotation marks. Because it's in the same folder as the code itself. Get it, e.g. from https://github.com/Andymann/ArduinoTapTempo
#include <uClock.h> // FORCE 2.1.0
#include <Button2.h>  // FORCE 2.2.4
#include "TinyPixels.h"  // minimal WS2812 driver, replaces Adafruit_NeoPixel
#include "MIDIUSB.h"
#include <EEPROM.h>
#include <Wire.h>



/*
    SELECT WHICH HARDWARE WILL BE USED
*/
//#define V3_PROTOBOARD
//#define V3_PCB
#define V3_PCB_0125

/*
  Select which type of display will be used
*/

#define DISPLAY_128x64

/*
  Encoder: one step per detent. The encoder passes through all 4 quadrature
  states per detent; a step is counted when it comes to rest in the detent
  state again, after having moved at least half way (2 states).
*/
#define ENCODER_MIN_TRANSITIONS 2


#ifdef DISPLAY_128x64
#include "SSD1306Ascii.h"
#include "SSD1306AsciiWire.h"
// 0X3C+SA0 - 0x3C or 0x3D
#define DISPLAY_I2C_ADDRESS 0x3C
SSD1306AsciiWire i2cDisplay;
#endif


#ifdef V3_PROTOBOARD
#define TAPBUTTON 0
#define STARTBUTTON 1
#define STOPBUTTON 2
#define PRESETBUTTON1 3
#define PRESETBUTTON2 4
#define PRESETBUTTON3 5
#define PRESETSWITCH1 6
#define PRESETSWITCH2 7
#define PRESETSWITCH3 8
#define ENCODERCLICK 13
#define ENCODERPINA 14
#define ENCODERPINB 15
#endif

#ifdef V3_PCB
#define TAPBUTTON 0
#define STARTBUTTON 1
#define STOPBUTTON 2
#define PRESETBUTTON1 3
#define PRESETBUTTON2 4
#define PRESETBUTTON3 5
#define PRESETSWITCH1 6
#define PRESETSWITCH2 7
#define PRESETSWITCH3 8
#define ENCODERCLICK 12
#define ENCODERPINA 13
#define ENCODERPINB 14
#endif



#ifdef V3_PCB_0125
#define TAPBUTTON 0
#define STARTBUTTON 1
#define STOPBUTTON 2
#define PRESETBUTTON1 3
#define PRESETBUTTON2 4
#define PRESETBUTTON3 5
#define PRESETSWITCH1 6
#define PRESETSWITCH2 7
#define PRESETSWITCH3 8
#define ENCODERCLICK 12
#define ENCODERPINA 13
#define ENCODERPINB 14

uint8_t latchPin = 19;
uint8_t clockPin = 5;
uint8_t dataPin = 4;
uint8_t numOfRegisters = 2;
byte registerState[2];

bool bWaitSyncStop = false;
bool bWaitSyncStop_old = false;

#define SYNC_START_STOP A3
#endif

#define MEMLOC_PRESET_1 10
#define MEMLOC_PRESET_2 20
#define MEMLOC_PRESET_3 30
#define MEMLOC_MODE 40
#define MEMLOC_QRSOFFSET 50
#define MEMLOC_CLOCKDIVIDERINDEX 60
#define MEMLOC_LED_ON 70



#define VERSION "3.61"
#define DEMUX_PIN A0

#define SYNC_TX_PIN A2
#define SYNC_TX_REG_PIN 14
#define SYNC_STARTSTOP_REG_PIN 15

CD74HC4067 mux(6, 7, 8, 9);  // create a new CD74HC4067 object with its four select lines

#define NUM_LEDS 4
#define DATA_PIN 10
uint8_t LED_ON = 50;  // LED brightness, adjustable 100-200 via brightness mode
#define LED_OFF 0
#define LED_MAXBRIGHT 200
#define LED_MINBRIGHT 10
TinyPixels<NUM_LEDS+1> pixels;  // data on DATA_PIN (D10 = PB6, fixed in TinyPixels.h)

#define MIDI_CLOCK 0xF8
#define MIDI_START 0xFA
#define MIDI_STOP 0xFC

#define INTERNAL_PPQN 24  // needs to be 24 for CV/ Gate to work properly

uint8_t iQuantizeRestartOffset;  // Damit ein restart sehr genau ankommt; test per Ableton Metronom: 2 ist sweet spot, 24 sendet stop auf der '3'
uint8_t iClockDividerIndex=0;
const uint8_t CLOCKDIVIDER[] = {1, 2, 4, 8, 16, 32, 64};
const uint8_t CLOCKDIVIDERSTEPS = 7;

#define NEXTPRESET_NONE 0
#define NEXTPRESET_1 1
#define NEXTPRESET_2 2
#define NEXTPRESET_3 3
uint8_t iNextPreset;

TapTempo tapTempo;
Button2 btnHelper_TAP;
Button2 btnHelper_START;
Button2 btnHelper_STOP;
Button2 btnHelper_PRESET1;
Button2 btnHelper_PRESET2;
Button2 btnHelper_PRESET3;

uint8_t bpm_blink_timer = 1;
float fBPM_Cache = 94.0;
bool bQuantizeRestartWaiting = false;
uint8_t iMeasureCount = 0;

float fBPM_Preset1 = 80.0;
float fBPM_Preset2 = 100.0;
float fBPM_Preset3 = 120.0;

bool bIsPlaying = false;
// Nudge: hold TAP, then hold PRESET1 (-5%) or PRESET3 (+5%). Standalone modes only.
#define NUDGE_FACTOR 0.05
int8_t iNudgeDir = 0;           // -1 = nudge-, +1 = nudge+, 0 = off
float fBPM_BeforeNudge;         // tempo to return to when the nudge ends
bool bPreset1IsNudge = false;   // current PRESET1 press started while TAP was held
bool bPreset3IsNudge = false;   // current PRESET3 press started while TAP was held

uint8_t DISPLAYUPDATE_NONE = 0;
uint8_t DISPLAYUPDATE_ALL = 1;
uint8_t DISPLAYUPDATE_BLINKER_ON = 2;
uint8_t DISPLAYUPDATE_BLINKER_OFF = 3;
uint8_t DISPLAYUPDATE_BPM = 4;
uint8_t iUpdateDisplayMode = DISPLAYUPDATE_NONE;

volatile uint8_t encoder0State = 0;  // 2-bit: bit1=A, bit0=B (written in sampleEncoder ISR)
volatile int8_t  encoder0Accum = 0;  // transitions since last detent (written in encoder ISR)
uint8_t encoder0RestState = 0;        // pin state at a detent, read at startup
volatile int8_t  encoder0Steps = 0;  // detent steps not yet handled by loop()

bool bFadePreset = true;

#define CLOCKMODE_STANDALONE_A 1  // Send Midi-Start on quantized restart
#define CLOCKMODE_STANDALONE_B 2  // Send Midi Stop-Start on quantized restart
#define CLOCKMODE_FOLLOW_24PPQN_DIN 3
#define CLOCKMODE_FOLLOW_24PPQN_USB 4
#define MODECOUNT 4
uint8_t arrModes[] = { CLOCKMODE_STANDALONE_B, CLOCKMODE_STANDALONE_A, CLOCKMODE_FOLLOW_24PPQN_DIN, CLOCKMODE_FOLLOW_24PPQN_USB};

// you can define whether clock-ticks ("0xF8") are sent continuously or only when the box is playing
// First option might improve syncing for, e.g., Ableton and other products that adopt to midi clock rather slowly
#define SENDCLOCK_ALWAYS 1
#define SENDCLOCK_WHENPLAYING 2

uint8_t iClockBehaviour = SENDCLOCK_ALWAYS;
uint8_t iClockMode;

bool muxValue[] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };  // The value of the Buttons as read from the multiplexer

midiEventPacket_t midiPacket;

int iTickCounter = 0;
bool bFirmwareUpdateMode = false;
bool bDisplayBlinker = false;
bool bStaticContentDrawnOnce = false;
uint8_t iDrawnScreen = 0xFF;  // screen layout currently on the OLED (0xFF = unknown, forces a full clear)

uint8_t iBeatCounter = 0;
uint8_t iBeatCounter_old = 255;

const float TARGET_BPM_NONE = .0;
float fTargetBPM = TARGET_BPM_NONE;
float fBPM_Diff = TARGET_BPM_NONE;

void setup() {
  iNextPreset = NEXTPRESET_NONE;
  Serial1.begin(31250);
  pixels.begin();
  ledInit();
  pinMode(DEMUX_PIN, INPUT);  // Set as input for reading through signal pin
  pinMode(SYNC_TX_PIN, OUTPUT);

  tapTempo.setTotalTapValues(4);

  btnHelper_TAP.begin(VIRTUAL_PIN);
  btnHelper_TAP.setButtonStateFunction(tapButtonStateHandler);
  btnHelper_TAP.setTapHandler(tapHandler);

  btnHelper_START.begin(VIRTUAL_PIN);
  btnHelper_START.setButtonStateFunction(startButtonStateHandler);
  btnHelper_START.setTapHandler(startHandler);

  btnHelper_STOP.begin(VIRTUAL_PIN);
  btnHelper_STOP.setButtonStateFunction(stopButtonStateHandler);
  btnHelper_STOP.setTapHandler(stopHandler);

  btnHelper_PRESET1.setButtonStateFunction(preset1ButtonStateHandler);
  btnHelper_PRESET1.begin(VIRTUAL_PIN, INPUT, false);
  btnHelper_PRESET1.setLongClickTime(1000);
  btnHelper_PRESET1.setClickHandler(preset1ClickHandler);
  btnHelper_PRESET1.setLongClickDetectedHandler(preset1LongclickHandler);
  btnHelper_PRESET1.setPressedHandler(preset1PressedHandler);

  btnHelper_PRESET2.setButtonStateFunction(preset2ButtonStateHandler);
  btnHelper_PRESET2.begin(VIRTUAL_PIN, INPUT, false);
  btnHelper_PRESET2.setLongClickTime(1000);
  btnHelper_PRESET2.setClickHandler(preset2ClickHandler);
  btnHelper_PRESET2.setLongClickDetectedHandler(preset2LongclickHandler);

  btnHelper_PRESET3.setButtonStateFunction(preset3ButtonStateHandler);
  btnHelper_PRESET3.begin(VIRTUAL_PIN, INPUT, false);
  btnHelper_PRESET3.setLongClickTime(1000);
  btnHelper_PRESET3.setClickHandler(preset3ClickHandler);
  btnHelper_PRESET3.setLongClickDetectedHandler(preset3LongclickHandler);
  btnHelper_PRESET3.setPressedHandler(preset3PressedHandler);

#ifdef DISPLAY_128x64
  Wire.begin();
  Wire.setClock(400000L);
  i2cDisplay.begin(&Adafruit128x64, DISPLAY_I2C_ADDRESS);
#endif


  getPresetsFromEeprom();
  iClockMode = getModeFromEeprom();
  iQuantizeRestartOffset = getQRSOffsetFromEeprom();
  iClockDividerIndex = getClockDividerIndexFromEeprom();
  {
    uint8_t val = EEPROM.read(MEMLOC_LED_ON);
    if (val >= LED_MINBRIGHT && val <= LED_MAXBRIGHT) {
      LED_ON = val;
    }
  }

  readMux();
  if (muxValue[STOPBUTTON] == 1) {
    bFirmwareUpdateMode = true;
    uClock.stop();
    ledRed();
    showUpdateInfo();
    return;
  }

  showInfo(2000);
  clearDisplay();
  ledOff();

  initClock();
  processModeSwitch();
  startEncoderSampling();

  #ifdef V3_PCB_0125
    pinMode(SYNC_START_STOP, OUTPUT);
    digitalWrite(SYNC_START_STOP, LOW );
    initShifRegisters();
    //Midi 0: Register PIN 8
    for(uint8_t i=0; i<16; i++){
      shiftRegisterWrite( i, 1);
    }
    // Disable Sync Out 0
    //shiftRegisterWrite( 14, 0);

    // Disable Sync Out 1
    shiftRegisterWrite( SYNC_STARTSTOP_REG_PIN, 0);
  #endif

}  //setup

#ifdef V3_PCB_0125
void shiftRegisterWrite(int pin, bool state){
	//Determines register
	int reg = pin / 8;
	//Determines pin for actual register
	int actualPin = pin - (8 * reg);

	//Begin session
	digitalWrite(latchPin, LOW);

	for (int i = 0; i < numOfRegisters; i++){
		//Get actual states for register
		byte* states = &registerState[i];

		//Update state
		if (i == reg){
			bitWrite(*states, actualPin, state);
		}

		//Write
		shiftOut(dataPin, clockPin, MSBFIRST, *states);
	}

	//End session
	digitalWrite(latchPin, HIGH);
}
#endif

#ifdef V3_PCB_0125
void initShifRegisters(){
  //Initialize array
	for (size_t i = 0; i < numOfRegisters; i++) {
		registerState[i] = 0;
	}

	//set pins to output so you can control the shift register
	pinMode(latchPin, OUTPUT);
	pinMode(clockPin, OUTPUT);
	pinMode(dataPin, OUTPUT);
}
#endif

void initClock() {
  // Inits the clock
  uClock.init();
  // Set the callback function for the clock output to send MIDI Sync message.
  // uClock 2.1.0 defaults to 96 PPQN; the callback must fire 24x per quarter note
  // (MIDI clock rate, also required for CV/Gate). Without this the clock runs 4x too fast.
  uClock.setPPQN(uClock.PPQN_24);
  uClock.setOnPPQN(ClockOutPPQN);
  //uClock.setOnSync24(ClockOutPPQN);
  // Set the callback function for MIDI Start and Stop messages.
  uClock.setOnClockStart(onClockStart);
  uClock.setOnClockStop(onClockStop);
  // Set the clock BPM
  setGlobalBPM(fBPM_Cache);
}


void updateDisplay(bool pClearAll, bool pBLinkerOnOff, bool pClearBPM) {
#ifdef DISPLAY_128x64
  updateDisplay_128x64(pClearAll, pBLinkerOnOff, pClearBPM);
#endif

}

const uint8_t CONFIGCHANGE_NONE = 0;
const uint8_t CONFIGCHANGE_MODE = 1;
const uint8_t CONFIGCHANGE_QRS = 2;
const uint8_t CONFIGCHANGE_CLOCKDIVIDER = 3;
const uint8_t CONFIGCHANGE_BRIGHTNESS = 4;
uint8_t iConfigChangeMode = CONFIGCHANGE_NONE;



void loop() {

  if (bFirmwareUpdateMode) {
    // engaged in setup()
    // when uploading new stuff it might be
    // beneficial to not continuously shoot midi data (via USB)
    delay(100);
    return;
  }

  readMux();  // writes into muxValue[]

  tapTempo.update(false);
  btnHelper_TAP.loop();
  btnHelper_START.loop();
  btnHelper_STOP.loop();
  btnHelper_PRESET1.loop();
  btnHelper_PRESET2.loop();
  btnHelper_PRESET3.loop();
  handleNudge();

  if ((muxValue[ENCODERCLICK] == 1) && (muxValue[STARTBUTTON] == 1)) {
    if (iConfigChangeMode == CONFIGCHANGE_NONE) {  // preventing loops when 2 buttons are pressed, using only one boolean for every mode switch
      iConfigChangeMode = CONFIGCHANGE_MODE;
      switchMode();                            //{ // CLOCKMODE_STANDALONE_A, CLOCKMODE_STANDALONE_B, ... new mode in iClockMode and EEPROM
      processModeSwitch();                     //
      iUpdateDisplayMode = DISPLAYUPDATE_ALL;  //we can set this everywhere throughout the code.
    }
  } else if ((muxValue[ENCODERCLICK] == 1) && (muxValue[STOPBUTTON] == 1)) {
    if (iConfigChangeMode == CONFIGCHANGE_NONE) {
      iConfigChangeMode = CONFIGCHANGE_QRS;
      iUpdateDisplayMode = DISPLAYUPDATE_ALL;
    }
  } else if ((muxValue[ENCODERCLICK] == 1) && (muxValue[TAPBUTTON] == 1)) {
    if (iConfigChangeMode == CONFIGCHANGE_NONE) {
      iConfigChangeMode = CONFIGCHANGE_CLOCKDIVIDER;
      iUpdateDisplayMode = DISPLAYUPDATE_ALL;
    }
  } else if ((muxValue[STARTBUTTON] == 1) && (muxValue[STOPBUTTON] == 1) && (muxValue[ENCODERCLICK] == 0)) {
    if (iConfigChangeMode == CONFIGCHANGE_NONE) {
      iConfigChangeMode = CONFIGCHANGE_BRIGHTNESS;
      iUpdateDisplayMode = DISPLAYUPDATE_ALL;
    }
  }


  if (iConfigChangeMode != CONFIGCHANGE_NONE) {
    if ((muxValue[ENCODERCLICK] == 0) && (muxValue[STARTBUTTON] == 0) && (muxValue[STOPBUTTON] == 0)) {
      if (iConfigChangeMode == CONFIGCHANGE_QRS) {
        if (getQRSOffsetFromEeprom() != iQuantizeRestartOffset) {
          EEPROM.update(MEMLOC_QRSOFFSET, byte(iQuantizeRestartOffset));
          ledRed();
          delay(500);
          ledOff();
        }
      } else if (iConfigChangeMode == CONFIGCHANGE_CLOCKDIVIDER) {
        if (getClockDividerIndexFromEeprom() != iClockDividerIndex) {
          EEPROM.update(MEMLOC_CLOCKDIVIDERINDEX, byte(iClockDividerIndex));
          ledRed();
          delay(500);
          ledOff();
        }
      } else if (iConfigChangeMode == CONFIGCHANGE_BRIGHTNESS) {
        if (EEPROM.read(MEMLOC_LED_ON) != LED_ON) {
          EEPROM.update(MEMLOC_LED_ON, LED_ON);
          ledRed();
          delay(500);
          ledOff();
        }
      }
      iConfigChangeMode = CONFIGCHANGE_NONE;
      iUpdateDisplayMode = DISPLAYUPDATE_ALL;
    }
  }

  // regularly check for BPM updates
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    if (abs(tapTempo.getBPM() - fBPM_Cache) >= 1.0) {  // neue BPM
      fBPM_Cache = uint8_t(tapTempo.getBPM());         // Nur ganzzahlige Werte darstellen, Rundungsfehler ueberdecken
      uClock.setTempo(fBPM_Cache);
      iUpdateDisplayMode = DISPLAYUPDATE_ALL;
    }
  } else if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_DIN) {
    if (abs(tapTempo.getBPM() - fBPM_Cache) >= 1.0) {  // neue BPM
      fBPM_Cache = uint8_t(tapTempo.getBPM());
      //uClock.setTempo( fBPM_Cache );  //Clock is deactivated in FOLLO_24PPQN-Modes
    }
    checkMidiDIN();
  } else if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB) {
    if (abs(tapTempo.getBPM() - fBPM_Cache) >= 1.0) {  // neue BPM
      fBPM_Cache = uint8_t(tapTempo.getBPM());
      //uClock.setTempo( fBPM_Cache );
    }
    checkMidiUSB();
  } 


  int iEncoder = queryEncoder();

  if (iEncoder != 0) {
    if (iConfigChangeMode == CONFIGCHANGE_NONE) {
      if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
        if (muxValue[ENCODERCLICK] == 0) {
          // Encoder drehen
          fBPM_Cache += iEncoder;
        } else {
          // Encoder drücken und drehen
          fBPM_Cache += iEncoder * 5;
        }
        iUpdateDisplayMode = DISPLAYUPDATE_ALL;
        setGlobalBPM(fBPM_Cache);
      }
    } else if (iConfigChangeMode == CONFIGCHANGE_QRS) {
      iQuantizeRestartOffset = constrain((int)iQuantizeRestartOffset + iEncoder, 1, INTERNAL_PPQN);
      iUpdateDisplayMode = DISPLAYUPDATE_ALL;
    } else if (iConfigChangeMode == CONFIGCHANGE_CLOCKDIVIDER) {
      iClockDividerIndex = constrain((int)iClockDividerIndex + iEncoder, 0, CLOCKDIVIDERSTEPS - 1);
      iUpdateDisplayMode = DISPLAYUPDATE_ALL;
    } else if (iConfigChangeMode == CONFIGCHANGE_BRIGHTNESS) {
      int newVal = (int)LED_ON + iEncoder*10;
      if (newVal < LED_MINBRIGHT) newVal = LED_MINBRIGHT;
      if (newVal > LED_MAXBRIGHT) newVal = LED_MAXBRIGHT;
      LED_ON = (uint8_t)newVal;
      iUpdateDisplayMode = DISPLAYUPDATE_ALL;
    }
  }

  if (iNextPreset != NEXTPRESET_NONE) {
    //selectPreset(iNextPreset);
    if( !bFadePreset ){
      setPreset( iNextPreset );
    }else{
      fadePreset( iNextPreset );
    }
    iNextPreset = NEXTPRESET_NONE;
  }

  if(iBeatCounter != iBeatCounter_old){
    nextBeat();
    iBeatCounter_old = iBeatCounter;
  }


  //We only update the display max once per loop to save on resources
  if (iUpdateDisplayMode != DISPLAYUPDATE_NONE) {
    if (iUpdateDisplayMode == DISPLAYUPDATE_ALL) {
      bStaticContentDrawnOnce = false;
      updateDisplay(true, false, false);
    } else if (iUpdateDisplayMode == DISPLAYUPDATE_BLINKER_ON) {
      updateDisplay(false, true, false);
      if ((iClockMode == CLOCKMODE_FOLLOW_24PPQN_DIN)||(iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB)){
        pixels.setPixelColor(4, pixels.Color(LED_ON, LED_ON, LED_OFF));
        pixels.show();
      }
    } else if (iUpdateDisplayMode == DISPLAYUPDATE_BLINKER_OFF) {
      updateDisplay(false, false, false);
      if ((iClockMode == CLOCKMODE_FOLLOW_24PPQN_DIN)||(iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB)){
        pixels.setPixelColor(4, pixels.Color(LED_OFF, LED_OFF, LED_OFF));
        pixels.show();
      }
    } else if (iUpdateDisplayMode == DISPLAYUPDATE_BPM) {
      updateDisplay(false, false, true);
    }

    iUpdateDisplayMode = DISPLAYUPDATE_NONE;
  }
}

// every quarter note. Keep resources low over here because it might silently slow down the clock
void nextBeat(){
  //Tempo-ease
  if(fTargetBPM != TARGET_BPM_NONE){
    //if((abs(uClock.getTempo() - fTargetBPM)>3.) && ( bIsPlaying )){
      if((abs(uClock.getTempo() - fTargetBPM)>3.) && ( bFadePreset )){
      setGlobalBPM( uClock.getTempo()  + fBPM_Diff/16.);
    }else{
      setGlobalBPM( fTargetBPM );
      fBPM_Cache = uint8_t(fTargetBPM);
      fTargetBPM = TARGET_BPM_NONE;
      iUpdateDisplayMode = DISPLAYUPDATE_ALL;
    }
  }
}

// Standalone, follow ...
void switchMode() {
  for (int i = 0; i < MODECOUNT; i++) {
    if (iClockMode == arrModes[i]) {
      iClockMode = arrModes[(i + 1) % MODECOUNT];
      iTickCounter = 0;
      EEPROM.update(MEMLOC_MODE, byte(iClockMode));
      break;
    }
  }
}


void processModeSwitch() {
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    if (iClockBehaviour == SENDCLOCK_ALWAYS) {
      uClock.start();
    }

  } else if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_DIN) {
    stopPlaying(true);
    uClock.stop();
    iUpdateDisplayMode = DISPLAYUPDATE_ALL;

  } else if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB) {
    stopPlaying(true);
    uClock.stop();
    iUpdateDisplayMode = DISPLAYUPDATE_ALL;

  } 
}

void checkMidiUSB() {
  if (iConfigChangeMode != CONFIGCHANGE_NONE) {
    return;
  }
  midiPacket = MidiUSB.read();
  if (midiPacket.header != 0) {
    if ((midiPacket.header & 0x0F) != 0x0F) {
      return;
    }
  } else {
    return;
  }
  if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB) {
    // no Processing at first. just passthru of incoming clock data to make everything hyper-tight
    if ((midiPacket.byte1 == MIDI_CLOCK) || (midiPacket.byte1 == MIDI_START) || (midiPacket.byte1 == MIDI_STOP)) {
      Serial1.write(midiPacket.byte1);
    }

    if (midiPacket.byte1 == MIDI_START) {
      bIsPlaying = true;
      iTickCounter = 0;
      return;
    }

    if (midiPacket.byte1 == MIDI_STOP) {
      bIsPlaying = false;
      return;
    }

    if (midiPacket.byte1 == MIDI_CLOCK) {

      if ((iTickCounter == 0) || (iTickCounter == 24) || (iTickCounter == 48) || (iTickCounter == 72)) {
        iUpdateDisplayMode = DISPLAYUPDATE_BLINKER_ON;
      }

      if ((iTickCounter == 8) || (iTickCounter == 32) || (iTickCounter == 56) || (iTickCounter == 80)) {
        iUpdateDisplayMode = DISPLAYUPDATE_BLINKER_OFF;
      }

      if (iTickCounter > INTERNAL_PPQN*4 -2) {
        iTickCounter = 0;
      } else {
        iTickCounter++;
      }
      handleCVGate(iTickCounter);
      handleLED(iTickCounter);
    }

  }
}


// uClock does NOT run in this mode. Clock data are passed thru, LED pattern is handled by counting and processing impulses.
// no tapTempo.update() since we do no show the BPM because processing and displaying potentially costs already sparse resources.
// Furthermore, tapTempo() needs time to adjust and would make it potentially sloppy.
void checkMidiDIN() {
  if (iConfigChangeMode != CONFIGCHANGE_NONE) {
    return;
  }

  if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_DIN) {
    if (Serial1.available() > 0) {
      midiPacket.byte1 = Serial1.read();
    } else {
      return;
    }
    // no Processing at first. just passthru of incoming clock data to make everything hyper-tight
    if ((midiPacket.byte1 == MIDI_CLOCK) || (midiPacket.byte1 == MIDI_START) || (midiPacket.byte1 == MIDI_STOP)) {
      midiEventPacket_t p = { 0x0F, midiPacket.byte1, 0, 0 };
      MidiUSB.sendMIDI(p);
      MidiUSB.flush();
      Serial1.write(midiPacket.byte1);
    }

    if (midiPacket.byte1 == MIDI_START) {
      bIsPlaying = true;
      iTickCounter = 0;
      return;
    }

    if (midiPacket.byte1 == MIDI_STOP) {
      bIsPlaying = false;
      return;
    }

    if (midiPacket.byte1 == MIDI_CLOCK) {

      if ((iTickCounter == 0) || (iTickCounter == 24) || (iTickCounter == 48) || (iTickCounter == 72)) {
        iUpdateDisplayMode = DISPLAYUPDATE_BLINKER_ON;
      }

      if ((iTickCounter == 8) || (iTickCounter == 32) || (iTickCounter == 56) || (iTickCounter == 80)) {
        iUpdateDisplayMode = DISPLAYUPDATE_BLINKER_OFF;
      }

      if (iTickCounter > INTERNAL_PPQN*4 -2) {
        iTickCounter = 0;
      } else {
        iTickCounter++;
      }
      handleCVGate(iTickCounter);
      handleLED(iTickCounter);
    }


  } 
}

/*
void selectPreset(uint8_t pPresetID) {
  if( !bIsPlaying ){
    if (pPresetID == NEXTPRESET_1) {
      fBPM_Cache = uint8_t(fBPM_Preset1);
      setGlobalBPM(fBPM_Preset1);
    } else if (pPresetID == NEXTPRESET_2) {
      fBPM_Cache = uint8_t(fBPM_Preset2);
      setGlobalBPM(fBPM_Preset2);
    } else if (pPresetID == NEXTPRESET_3) {
      fBPM_Cache = uint8_t(fBPM_Preset3);
      setGlobalBPM(fBPM_Preset3);
    }
    iUpdateDisplayMode = DISPLAYUPDATE_ALL;
  }else{
    // Tempo-ease, Tempo-fade
    if (pPresetID == NEXTPRESET_1) {
      fTargetBPM = fBPM_Preset1;
    } else if (pPresetID == NEXTPRESET_2) {
      fTargetBPM = fBPM_Preset2;
    } else if (pPresetID == NEXTPRESET_3) {
      fTargetBPM = fBPM_Preset3;
    }
    fBPM_Diff = fTargetBPM - uClock.getTempo();
    iBeatCounter = 0;
  }
}
*/

void setPreset(uint8_t pPresetID){
   if (pPresetID == NEXTPRESET_1) {
      fBPM_Cache = uint8_t(fBPM_Preset1);
      setGlobalBPM(fBPM_Preset1);
    } else if (pPresetID == NEXTPRESET_2) {
      fBPM_Cache = uint8_t(fBPM_Preset2);
      setGlobalBPM(fBPM_Preset2);
    } else if (pPresetID == NEXTPRESET_3) {
      fBPM_Cache = uint8_t(fBPM_Preset3);
      setGlobalBPM(fBPM_Preset3);
    }
    iUpdateDisplayMode = DISPLAYUPDATE_ALL;
}

void fadePreset(uint8_t pPresetID){
  // Tempo-ease, Tempo-fade
    if (pPresetID == NEXTPRESET_1) {
      fTargetBPM = fBPM_Preset1;
    } else if (pPresetID == NEXTPRESET_2) {
      fTargetBPM = fBPM_Preset2;
    } else if (pPresetID == NEXTPRESET_3) {
      fTargetBPM = fBPM_Preset3;
    }
    fBPM_Diff = fTargetBPM - uClock.getTempo();
    iBeatCounter = 0;
}

void readMux() {
  // loop through channels 0 - 15
  for (byte i = 0; i < 16; i++) {
    // The encoder ISR also switches the mux: select + read must not be split.
    noInterrupts();
    mux.channel(i);
    muxValue[i] = digitalRead(DEMUX_PIN);
    interrupts();
  }
}

// The callback function wich will be called by Clock each Pulse of clock resolution.
void ClockOutPPQN(uint32_t tick) {
  // Send MIDI_CLOCK to external gears in standalone mode. Other modes to a passthru of incoming data and
  // only need the clock for displaying stuff
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    sendMidiClock();
  }
  handleClockTick(tick);
}


// The callback function wich will be called when clock starts by using Clock.start() method.
void onClockStart() {
  //sendMidiStart();
}

// The callback function wich will be called when clock stops by using Clock.stop() method.
void onClockStop() {
  //sendMidiStop();
  //ledOff();
}

/*
uint8_t countTick(uint8_t pMultiplier) {
  if (iTickCounter >= INTERNAL_PPQN * pMultiplier - 1) {
    iTickCounter = 0;
  } else {
    iTickCounter++;
  }
  return iTickCounter;
}
*/

void sendMidiClock() {
  midiEventPacket_t p = { 0x0F, MIDI_CLOCK, 0, 0 };
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    MidiUSB.sendMIDI(p);
    MidiUSB.flush();
    Serial1.write(MIDI_CLOCK);
  } else if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB) {
    Serial1.write(MIDI_CLOCK);
  }
}

void sendMidiStart() {
  midiEventPacket_t p = { 0x0F, MIDI_START, 0, 0 };
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    MidiUSB.sendMIDI(p);
    MidiUSB.flush();
    Serial1.write(MIDI_START);
  } else if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_DIN) {
    MidiUSB.sendMIDI(p);
    MidiUSB.flush();
    Serial1.write(MIDI_START);
  } else if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB) {
    Serial1.write(MIDI_START);
  }
}

void sendMidiStop() {
  midiEventPacket_t p = { 0x0F, MIDI_STOP, 0, 0 };
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    MidiUSB.sendMIDI(p);
    MidiUSB.flush();
    Serial1.write(MIDI_STOP);
  } else if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_DIN) {
    MidiUSB.sendMIDI(p);
    MidiUSB.flush();
    Serial1.write(MIDI_STOP);
  } else if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB) {
    Serial1.write(MIDI_STOP);
  }
}

void handleClockTick(uint32_t tick) {
  if (bQuantizeRestartWaiting == true) {
    if ((tick % (INTERNAL_PPQN * 4) == (INTERNAL_PPQN*4 - iQuantizeRestartOffset))) {
      if (iClockMode == CLOCKMODE_STANDALONE_B) {
        sendMidiStop();
      }
    }

    //send midi Start on the one
    if (tick % (INTERNAL_PPQN * 4)==0){
      if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B) ) {
        sendMidiStart();
        //syncPlayheadReset();
        bQuantizeRestartWaiting = false;
      }
    }
    
  }

  handleCVGate(tick);
  handleLED(tick);
}

void handleCVGate(uint32_t tick){
  //CV Gate out
  if (!(tick % (6*CLOCKDIVIDER[iClockDividerIndex]))) {
    if( bIsPlaying ){
      //unlike midi, sync clock is only sent when bIsPlaying
      digitalWrite(SYNC_TX_PIN, true);
    }else{
      #ifdef V3_PCB_0125
      if( bWaitSyncStop){
        // We send a pulse via tip of SYNC_OUT_1 to reset the playhead
        // This is a little hacky since we repurposed the connectors wich are both fed by SYNC_TX_PIN and then being
        // split at the shift register. That's why we need to set SYNC_TX_PIN to '1' in order to have the logic gate set to '1'
        // so that SYNC_TX_PIN and SYNC_STARTSTOP_REG_PIN can be set to '1' for the timespan of a tick to reset the playhead
        shiftRegisterWrite( SYNC_TX_REG_PIN, 0); // disable cv port for sending tempo info
        digitalWrite(SYNC_TX_PIN, true);
        shiftRegisterWrite( SYNC_STARTSTOP_REG_PIN, 1);
        bWaitSyncStop = false;
        bWaitSyncStop_old = true;
      }
      #endif
    }
    if(iBeatCounter<200){
      iBeatCounter++;
    }else{
      iBeatCounter=0;
    }
  }

  if (!((tick - 1) % (6*CLOCKDIVIDER[iClockDividerIndex]))) {
    if( bIsPlaying ){
      digitalWrite(SYNC_TX_PIN, false);
    }else{
      #ifdef V3_PCB_0125
      if(bWaitSyncStop_old == true){
        //sync stop LOW
        digitalWrite(SYNC_TX_PIN, false);
        shiftRegisterWrite( SYNC_TX_REG_PIN, 1);
        shiftRegisterWrite( SYNC_STARTSTOP_REG_PIN, 0);
        bWaitSyncStop_old = false;
      }
      #endif
    }
  }
}

void handleLED(uint32_t tick){
  // at the beginning or on every downbeat
  if ((tick == 1) || (!(tick % (INTERNAL_PPQN * 4)))) {
    bpm_blink_timer = 12;
    iMeasureCount = 0;
    ledIndicateMeasure(iMeasureCount);
    iUpdateDisplayMode = DISPLAYUPDATE_BLINKER_ON;
    iMeasureCount++;

    // QRS bei ClockMode_Follow. uClock laeuft nicht, deswegen der Umweg hierueber
    if((iClockMode == CLOCKMODE_FOLLOW_24PPQN_DIN) || (iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB)){ 
      if( bQuantizeRestartWaiting){
        sendMidiStart();
        bQuantizeRestartWaiting = false;
      }
    }


  } else if (!(tick % (INTERNAL_PPQN))) {  // each quarter note //led on
    bpm_blink_timer = 8;
    ledIndicateMeasure(iMeasureCount);
    iUpdateDisplayMode = DISPLAYUPDATE_BLINKER_ON;
    iMeasureCount++;

  } else if (!(tick % bpm_blink_timer)) {  // get led off
    if (!bQuantizeRestartWaiting) {
      ledOff();
      iUpdateDisplayMode = DISPLAYUPDATE_BLINKER_OFF;
    }
  }
}


void tapHandler(Button2& btn) {
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    if (millis() - tapTempo.getLastTapTime() >= 250) {
      tapTempo.update(true);
    }
  }
}

byte tapButtonStateHandler() {
  return muxValue[TAPBUTTON] == 0 ? false : true;
}


void startHandler(Button2& btn) {
  if (muxValue[ENCODERCLICK] == 0) {
    if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
      startPlaying(true);
    }
    if((iClockMode == CLOCKMODE_FOLLOW_24PPQN_DIN) || (iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB)){
      bQuantizeRestartWaiting = true;
    }
  }
}

void restartHandler(Button2& btn) {
}

void startPlaying(bool pSendMidi) {

  if ((!bIsPlaying) && (iConfigChangeMode == CONFIGCHANGE_NONE)) {
    if (pSendMidi) {
      sendMidiStart();
    }
    uClock.start();  //if already running this causes a clock reset (-> LED handling, tick,)
  } else {
    bQuantizeRestartWaiting = true;
  }
  bIsPlaying = true;
}

byte startButtonStateHandler() {
  return muxValue[STARTBUTTON] == 0 ? false : true;
}


void stopHandler(Button2& btn) {
  if (muxValue[ENCODERCLICK] == 0) {
    if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
      stopPlaying(true);
    }
  }
}

void stopPlaying(bool pSendMidi) {
  bIsPlaying = false;
  bQuantizeRestartWaiting = false;
  if (pSendMidi) {
    sendMidiStop();
  }
  #ifdef V3_PCB_0125
    digitalWrite(SYNC_TX_PIN, false); // otherwise the clock leel might be stuck to '1'
    syncPlayheadReset();
  #endif
  ledOff();
  if (iClockBehaviour == SENDCLOCK_WHENPLAYING) {
    uClock.stop();
  }
}

byte stopButtonStateHandler() {
  return muxValue[STOPBUTTON] == 0 ? false : true;
}


//Button or Footswitch
byte preset1ButtonStateHandler() {
  bool b = muxValue[PRESETBUTTON1] || muxValue[PRESETSWITCH1];
  //return muxValue[3] == 0 ? false : true;
  return b == 0 ? false : true;
}

void preset1ClickHandler(Button2& btn) {
  if (bPreset1IsNudge) return;
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    if (muxValue[ENCODERCLICK] == 1) {
      fBPM_Preset1 = tapTempo.getBPM();
      if (EEPROM.read(MEMLOC_PRESET_1) != byte(fBPM_Preset1)) {
        EEPROM.update(MEMLOC_PRESET_1, byte(fBPM_Preset1));
        ledRed();
        if (!bIsPlaying) {
          delay(500);
          ledOff();
        }
      }
    } else {
      iNextPreset = NEXTPRESET_1;
      bFadePreset = false;
    }
  }
}

void preset1LongclickHandler(Button2& btn){
  if (bPreset1IsNudge) return;
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    if (muxValue[ENCODERCLICK] == 0) {
      iNextPreset = NEXTPRESET_1;
      bFadePreset = true;
    }
  }
}

void preset2LongclickHandler(Button2& btn){
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    if (muxValue[ENCODERCLICK] == 0) {
      iNextPreset = NEXTPRESET_2;
      bFadePreset = true;
    }
  }
}

void preset3LongclickHandler(Button2& btn){
  if (bPreset3IsNudge) return;
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    if (muxValue[ENCODERCLICK] == 0) {
      iNextPreset = NEXTPRESET_3;
      bFadePreset = true;
    }
  }
}

#ifdef V3_PCB_0125
  // Resets the modular device's playhead position to 1st position.
  // Best done on STOP to accomodate for device's potential slow reaction time
  void syncPlayheadReset(){
    //Gonna send ResetPlay with next Tick
    bWaitSyncStop = true;
  }
#endif

byte preset2ButtonStateHandler() {
  bool b = muxValue[PRESETBUTTON2] || muxValue[PRESETSWITCH2];
  return b == 0 ? false : true;
}


void preset2ClickHandler(Button2& btn) {
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    if (muxValue[ENCODERCLICK] == 1) {
      fBPM_Preset1 = tapTempo.getBPM();
      if (EEPROM.read(MEMLOC_PRESET_2) != byte(fBPM_Preset2)) {
        EEPROM.update(MEMLOC_PRESET_2, byte(fBPM_Preset2));
        ledRed();
        if (!bIsPlaying) {
          delay(500);
          ledOff();
        }
      }
    } else {
      iNextPreset = NEXTPRESET_2;
      bFadePreset = false;
    }
  }
}


byte preset3ButtonStateHandler() {
  bool b = muxValue[PRESETBUTTON3] || muxValue[PRESETSWITCH3];
  return b == 0 ? false : true;
}

void preset3ClickHandler(Button2& btn) {
  if (bPreset3IsNudge) return;
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    if (muxValue[ENCODERCLICK] == 1) {
      fBPM_Preset3 = tapTempo.getBPM();
      if (EEPROM.read(MEMLOC_PRESET_3) != byte(fBPM_Preset3)) {
        EEPROM.update(MEMLOC_PRESET_3, byte(fBPM_Preset3));
        ledRed();
        if (!bIsPlaying) {
          delay(500);
          ledOff();
        }
      }
    } else {
      iNextPreset = NEXTPRESET_3;
      bFadePreset = false;
    }
  }
}


void setGlobalBPM(float f) {
  if ((iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B)) {
    tapTempo.setBPM(f);
  } else if ((iClockMode == CLOCKMODE_FOLLOW_24PPQN_DIN) || (iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB)) {
    //tapTempo.setBPM(f);
  } 
  uClock.setTempo(f);
}

void ledIndicateMeasure(int pMeasure) {
  // Beat LEDs are 0..NUM_LEDS-1. LED NUM_LEDS (the 5th) is the MIDI-in indicator
  // and must never be driven by the beat display.
  if (pMeasure >= NUM_LEDS) return;
  if (bIsPlaying) {
    if (bQuantizeRestartWaiting) {
      pixels.setPixelColor(pMeasure, pixels.Color(LED_ON, LED_OFF, LED_ON));
    } else {
      if (pMeasure == 0) {
        // same as ledGreen(), but without its own show(): one frame per beat
        pixels.clear();
        for (int i = 0; i < NUM_LEDS; i++) {
          pixels.setPixelColor(i, pixels.Color(LED_OFF, LED_ON, LED_OFF));
        }
      } else {
        pixels.clear();
        pixels.setPixelColor(pMeasure, pixels.Color(LED_OFF, LED_OFF, LED_ON));
      }
    }
    pixels.show();
  }
}

void ledGreen() {
  pixels.clear();
  for (int i = 0; i < NUM_LEDS; i++) {
    pixels.setPixelColor(i, pixels.Color(LED_OFF, LED_ON, LED_OFF));
  }
  pixels.show();
}

void ledOra() {
  pixels.clear();
  for (int i = 0; i < NUM_LEDS; i++) {
    pixels.setPixelColor(i, pixels.Color(7, 4, LED_OFF));
  }
  pixels.show();
}

void ledOra(uint8_t pPixel) {
  pixels.clear();
  for (uint8_t i = 0; i < pPixel; i++) {
    pixels.setPixelColor(i, pixels.Color(7, 4, LED_OFF));
  }
  pixels.show();
}

void ledOff() {
  pixels.clear();
  pixels.show();
}

void ledRed() {
  pixels.clear();
  for (int i = 0; i < NUM_LEDS; i++) {
    pixels.setPixelColor(i, pixels.Color(LED_ON, LED_OFF, LED_OFF));
  }
  pixels.show();
}

void ledPurple() {
  pixels.clear();
  for (int i = 0; i < NUM_LEDS; i++) {
    pixels.setPixelColor(i, pixels.Color(LED_ON, LED_OFF, LED_ON));
  }
  pixels.show();
}

void ledPurple(uint8_t pVal) {
  pixels.clear();
  //for (int i = 0; i < NUM_LEDS; i++) {
  pixels.setPixelColor(0, pixels.Color(LED_ON * (pVal / INTERNAL_PPQN) / 4, LED_OFF, LED_ON * (pVal / INTERNAL_PPQN) / 4));
  //}
  pixels.show();
}

void ledInit() {
  pixels.clear();
  for (int i = 0; i < NUM_LEDS; i++) {
    pixels.setPixelColor(i, pixels.Color(LED_OFF, LED_ON, LED_ON));
  }
  pixels.show();
}

void getPresetsFromEeprom() {
  uint8_t val;
  val = EEPROM.read(MEMLOC_PRESET_1);
  if (val != 255) {  // a.k.a. hier wurde schonmal etwas gespeichert
    fBPM_Preset1 = val;
  } else {
    fBPM_Preset1 = 80;
  }

  val = EEPROM.read(MEMLOC_PRESET_2);
  if (val != 255) {
    fBPM_Preset2 = val;
  }

  val = EEPROM.read(MEMLOC_PRESET_3);
  if (val != 255) {
    fBPM_Preset3 = val;
  }
}

uint8_t getModeFromEeprom() {
  uint8_t val;
  val = EEPROM.read(MEMLOC_MODE);
  if (val != 255) {  // a.k.a. hier wurde schonmal etwas gespeichert
    return val;
  } else {
    return CLOCKMODE_STANDALONE_A;
  }
}

uint8_t getQRSOffsetFromEeprom() {
  uint8_t val;
  val = EEPROM.read(MEMLOC_QRSOFFSET);
  if (val != 255) {  // a.k.a. hier wurde schonmal etwas gespeichert
    return val;
  } else {
    return 1;
  }
}

uint8_t getClockDividerIndexFromEeprom() {
  uint8_t val;
  val = EEPROM.read(MEMLOC_CLOCKDIVIDERINDEX);
  if (val != 255) {  // a.k.a. hier wurde schonmal etwas gespeichert
    return val;
  } else {
    return 0;
  }
}

// Returns -1 / +1
// Full quadrature state-table decoder. Uses both A and B on every poll so direction
// is determined from the state pair, not from sampling B at A's edge.
// Invalid transitions (bouncing, missed polls) contribute 0.
// Encoder is sampled at ~1 kHz from the Timer0 compare-B interrupt (Timer0
// already runs for millis(); compare B is unused). Polling it only once per
// loop() missed steps whenever the loop was busy, e.g. redrawing the display.
static const int8_t enc_table[16] = {
//  00  01  10  11  <- curr (bit1=A, bit0=B)
    0,  1, -1,  0,  // prev=00
   -1,  0,  0,  1,  // prev=01
    1,  0,  0, -1,  // prev=10
    0, -1,  1,  0   // prev=11
};

uint8_t readEncoderPins() {
  mux.channel(ENCODERPINA);
  uint8_t a = digitalRead(DEMUX_PIN);
  mux.channel(ENCODERPINB);
  uint8_t b = digitalRead(DEMUX_PIN);
  return (a ? 2 : 0) | (b ? 1 : 0);
}

void startEncoderSampling() {
  noInterrupts();
  encoder0State = readEncoderPins();
  encoder0RestState = encoder0State;  // the knob sits in a detent at power-up
  encoder0Accum = 0;
  encoder0Steps = 0;
  OCR0B = 128;              // fire halfway between millis() overflow interrupts
  TIFR0 = _BV(OCF0B);       // drop a stale flag
  TIMSK0 |= _BV(OCIE0B);
  interrupts();
}

ISR(TIMER0_COMPB_vect) {
  uint8_t currState = readEncoderPins();
  int8_t acc = encoder0Accum + enc_table[(encoder0State << 2) | currState];
  encoder0State = currState;
  if (currState == encoder0RestState) {
    // back in a detent: one step if it moved far enough, then re-sync
    int8_t steps = encoder0Steps;
    if (acc >= ENCODER_MIN_TRANSITIONS && steps < 100) steps++;
    else if (acc <= -ENCODER_MIN_TRANSITIONS && steps > -100) steps--;
    encoder0Steps = steps;
    acc = 0;
  }
  encoder0Accum = acc;
}

// Returns the number of steps (signed) turned since the last call.
int queryEncoder() {
  noInterrupts();
  int steps = encoder0Steps;
  encoder0Steps = 0;
  interrupts();
  return steps;
}

void clearDisplay() {
#ifdef DISPLAY_128x64
  i2cDisplay.clear();
  bStaticContentDrawnOnce = false;
  iDrawnScreen = 0xFF;
#endif

}

void showInfo(int pWaitMS) {
#ifdef DISPLAY_128x64
  showInfo_128x64(pWaitMS);
#endif

}


void showUpdateInfo() {
#ifdef DISPLAY_128x64
  showUpdateInfo_128x64();
#endif

}


bool isStandalone() {
  return (iClockMode == CLOCKMODE_STANDALONE_A) || (iClockMode == CLOCKMODE_STANDALONE_B);
}

// Physical TAP state. Don't use btnHelper_TAP.isPressed(): TAP is set up
// active-low (so its tap handler fires on the physical press), which makes
// isPressed() true while the button is released.
bool isTapHeld() {
  return muxValue[TAPBUTTON] == 1;
}

// A preset press is a nudge press if TAP is already held when it starts.
// Its click / long-click handlers are then skipped, so no preset gets selected.
void preset1PressedHandler(Button2& btn) {
  bPreset1IsNudge = isTapHeld();
}

void preset3PressedHandler(Button2& btn) {
  bPreset3IsNudge = isTapHeld();
}

// While TAP + PRESET1 / PRESET3 are held, run the clock 5% slower / faster.
// Releasing either button returns to the tempo from before the nudge.
void handleNudge() {
  int8_t dir = 0;
  if (isStandalone() && (iConfigChangeMode == CONFIGCHANGE_NONE) && isTapHeld()) {
    if (bPreset1IsNudge && btnHelper_PRESET1.isPressed()) {
      dir = -1;
    } else if (bPreset3IsNudge && btnHelper_PRESET3.isPressed()) {
      dir = 1;
    }
  }
  if (dir == iNudgeDir) return;

  if (iNudgeDir == 0) {
    fBPM_BeforeNudge = fBPM_Cache;  // nudge starts
    // Pressing TAP to enter nudge counted as a tap. Start a fresh tap chain so
    // the next TAP press (e.g. the next nudge) isn't measured against it.
    tapTempo.resetTapChain();
  }
  if (dir == 0) {
    fBPM_Cache = fBPM_BeforeNudge;  // nudge ends
  } else {
    fBPM_Cache = fBPM_BeforeNudge * (1.0 + dir * NUDGE_FACTOR);
  }
  setGlobalBPM(fBPM_Cache);
  iNudgeDir = dir;
  iUpdateDisplayMode = DISPLAYUPDATE_ALL;
}


#ifdef DISPLAY_128x64

void showInfo_128x64(int pWaitMS) {
  i2cDisplay.setFont(ZevvPeep8x16);
  clearDisplay();
  i2cDisplay.set2X();
  i2cDisplay.println("ClockBox");
  i2cDisplay.set1X();
  i2cDisplay.print("  Version ");
  i2cDisplay.println(VERSION);
  i2cDisplay.println();
  //i2cDisplay.println(" Andyland.info");
  i2cDisplay.println(" socialmidi.com");
  delay(pWaitMS);
}

// Prints the BPM as a whole number. The large font (Verdana_digits_24) has no
// '.', and decimals would not fit at 2X anyway. Rounds like the old
// String(float) display did (two decimals, then the integer part was visible).
void printBPM(float f) {
  i2cDisplay.print((uint16_t)(f + 0.005f));
}

// Draws a value at (pCol, current row) without clearing the screen first:
// afterwards it blanks the columns left of pCol and from the end of the text
// up to pEndCol, so leftovers of a previous, wider value disappear.
void clearAroundValue(uint8_t pCol, uint8_t pEndCol) {
  uint8_t r0 = i2cDisplay.row();
  uint8_t r1 = r0 + i2cDisplay.fontRows() - 1;
  if (i2cDisplay.col() <= pEndCol) {
    i2cDisplay.clear(i2cDisplay.col(), pEndCol, r0, r1);
  }
  if (pCol > 0) {
    i2cDisplay.clear(0, pCol - 1, r0, r1);
  }
}

void drawBPM() {
  i2cDisplay.setInvertMode(false);
  i2cDisplay.setFont(Verdana_digits_24);
  i2cDisplay.set2X();
  i2cDisplay.setRow(0);
  uint8_t col = (fBPM_Cache < 100) ? 30 : 15;
  i2cDisplay.setCol(col);
  printBPM(fBPM_Cache);
  clearAroundValue(col, 111);  // cols 112+ hold the beat blinker
}

// Prints the bottom status line (display rows 6-7) one pixel lower than
// SSD1306Ascii's 8-pixel row grid allows. ZevvPeep8x16 glyphs are 14 px tall
// inside 16 px, so the 1 px shift still fits on screen. Expects ZevvPeep8x16
// at 1X to be the current font (for letter spacing).
void printBottomLine(const char* pText) {
  uint8_t spacing = i2cDisplay.letterSpacing();
  for (uint8_t page = 0; page < 2; page++) {
    i2cDisplay.setCursor(1, 6 + page);
    for (const char* p = pText; *p; p++) {
      // fixed-width font: 6 header bytes, then 14 bytes per glyph (7 top, 7 bottom)
      const uint8_t* glyph = ZevvPeep8x16 + 6 + 14 * (uint8_t)(*p - 0x20);
      for (uint8_t c = 0; c < 7; c++) {
        uint8_t top = pgm_read_byte(glyph + c);
        uint8_t b = (page == 0) ? (uint8_t)(top << 1)
                                : (uint8_t)((pgm_read_byte(glyph + 7 + c) << 1) | (top >> 7));
        i2cDisplay.ssd1306WriteRamBuf(b);
      }
      for (uint8_t i = 0; i < spacing; i++) i2cDisplay.ssd1306WriteRamBuf(0);
    }
  }
}

void updateDisplay_128x64(bool pClearAll, bool pBLinkerOnOff, bool pClearBPM) {
  // Only wipe the whole screen when the layout changes. Value updates
  // (BPM, encoder edits, tempo fades) are drawn in place; a full clear on
  // every update is what made the display flicker.
  uint8_t screen = (iConfigChangeMode << 4) | iClockMode;
  if (screen != iDrawnScreen) {
    clearDisplay();
    iDrawnScreen = screen;
  }
  if ((iConfigChangeMode == CONFIGCHANGE_NONE) || (iConfigChangeMode == CONFIGCHANGE_MODE)) {
    if (iClockMode == CLOCKMODE_STANDALONE_A) {
      drawBPM();

      i2cDisplay.setFont(ZevvPeep8x16);
      i2cDisplay.set1X();
      printBottomLine("QRS Start");
      i2cDisplay.setCol(112);
      i2cDisplay.setInvertMode(pBLinkerOnOff);
      i2cDisplay.setRow(0);
      i2cDisplay.print("  ");
    } else if (iClockMode == CLOCKMODE_STANDALONE_B) {
      drawBPM();

      i2cDisplay.setFont(ZevvPeep8x16);
      i2cDisplay.set1X();
      printBottomLine("QRS Stop Start");
      i2cDisplay.setCol(112);
      i2cDisplay.setInvertMode(pBLinkerOnOff);
      i2cDisplay.setRow(0);
      i2cDisplay.print("  ");
    } else if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_DIN) {
      // BPM wird nicht gezeigt, kostet zuviel Resourcen
      if (bStaticContentDrawnOnce == false) {
        // das hier muss nur einmal gezeichnet werden
        i2cDisplay.setInvertMode(false);
        i2cDisplay.setFont(ZevvPeep8x16);
        i2cDisplay.set1X();
        i2cDisplay.setCol(1);
        i2cDisplay.setRow(1);
        i2cDisplay.print("Follow Clock");
        i2cDisplay.setCol(1);
        i2cDisplay.setRow(3);
        i2cDisplay.print("from DIN Midi");
        printBottomLine("ext.Clk DIN 24");
        bStaticContentDrawnOnce = true;
      }
      i2cDisplay.setRow(0);
      i2cDisplay.setCol(112);
      i2cDisplay.setInvertMode(pBLinkerOnOff);
      i2cDisplay.print("  ");

    } else if (iClockMode == CLOCKMODE_FOLLOW_24PPQN_USB) {
      if (bStaticContentDrawnOnce == false) {
        // das hier muss nur einmal gezeichnet werden
        i2cDisplay.setInvertMode(false);
        i2cDisplay.setFont(ZevvPeep8x16);
        i2cDisplay.set1X();
        i2cDisplay.setCol(1);
        i2cDisplay.setRow(1);
        i2cDisplay.print("Follow Clock");
        i2cDisplay.setCol(1);
        i2cDisplay.setRow(3);
        i2cDisplay.print("from USB Midi");
        printBottomLine("ext.Clk USB 24");
        bStaticContentDrawnOnce = true;
      }
      i2cDisplay.setRow(0);
      i2cDisplay.setCol(112);
      i2cDisplay.setInvertMode(pBLinkerOnOff);
      i2cDisplay.print("  ");
    } 
  } else if (iConfigChangeMode == CONFIGCHANGE_QRS) {
    if (bStaticContentDrawnOnce == false) {
      i2cDisplay.setFont(ZevvPeep8x16);
      i2cDisplay.setInvertMode(false);
      i2cDisplay.set1X();
      i2cDisplay.setRow(0);
      i2cDisplay.print("QRS Offset(PPQN):");
      i2cDisplay.setRow(3);
      i2cDisplay.set2X();
      bStaticContentDrawnOnce = true;
    }
    
    i2cDisplay.setRow(3);
    uint8_t col = (iQuantizeRestartOffset < 100) ? 30 : 15;
    i2cDisplay.setCol(col);
    i2cDisplay.print(iQuantizeRestartOffset);
    clearAroundValue(col, 127);

  } else if (iConfigChangeMode == CONFIGCHANGE_CLOCKDIVIDER) {
    if (bStaticContentDrawnOnce == false) {
      i2cDisplay.setFont(ZevvPeep8x16);
      i2cDisplay.setInvertMode(false);
      i2cDisplay.set1X();
      i2cDisplay.setRow(0);
      i2cDisplay.print("Clock Divider:");
      i2cDisplay.setRow(3);
      i2cDisplay.set2X();
      bStaticContentDrawnOnce = true;
    }
    i2cDisplay.setRow(3);
    i2cDisplay.setCol(40);
    i2cDisplay.print('/');
    i2cDisplay.print(CLOCKDIVIDER[iClockDividerIndex]);
    clearAroundValue(40, 127);
  } else if (iConfigChangeMode == CONFIGCHANGE_BRIGHTNESS) {
    if (bStaticContentDrawnOnce == false) {
      i2cDisplay.setFont(ZevvPeep8x16);
      i2cDisplay.setInvertMode(false);
      i2cDisplay.set1X();
      i2cDisplay.setRow(0);
      i2cDisplay.print("LED Brightness:");
      i2cDisplay.setRow(3);
      i2cDisplay.set2X();
      bStaticContentDrawnOnce = true;
    }
    i2cDisplay.setRow(3);
    i2cDisplay.setCol(30);
    i2cDisplay.print(LED_ON);
    clearAroundValue(30, 127);
  }
}



void showUpdateInfo_128x64() {
  clearDisplay();
  i2cDisplay.setFont(ZevvPeep8x16);
  i2cDisplay.set2X();
  i2cDisplay.println("ClockBox");
  i2cDisplay.set1X();
  i2cDisplay.println();
  i2cDisplay.println();
  i2cDisplay.println("   UpdateMode");
}

#endif
