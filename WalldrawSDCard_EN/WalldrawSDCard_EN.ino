//"Named" shops on Taobaohttps://somebodys.taobao.com/
//Update Date 2020/06/04
//Wall Drawing Machine
//Products corresponding to this program https://item.taobao.com/item.htm?id=597354643355

//Web version program connection:
//Github：  https://github.com/shihaipeng03/Walldraw

//This program draws by reading G-code files from an SD card. It requires an SD card reader module.
//Some of these parameters must be adjusted based on the measured installation distance; the system will not function correctly if uploaded without these changes. 
//Please refer to the documentation for instructions on how to make these adjustments.



#include <TinyStepper_28BYJ_48.h>		//For the stepper motor library: if you do not have this library, press Ctrl+Shift+I, search for "Stepper_28BYJ_48" in the Library Manager, and install it.
	//If you encounter an error, please watch the video tutorial, starting at the 2:30 mark. https://www.bilibili.com/video/BV1ff4y1975o/
#include <Servo.h>
#include <SD.h>  //An SD card reader module or a TF card reader module is required. If the library is not available, press Ctrl+Shift+I to search for SD in the Library Manager and install it.



//Debugging code flags, removing comments, will output debugging information (but the program will run slower).
//#define VERBOSE         (1)
//debug flag


#define STEPS_PER_TURN  (2048)  //A stepper motor has a step length of 2048 steps and a rotation speed of 360 degrees.
#define SPOOL_DIAMETER  (35)    //spool diameter (mm)
#define SPOOL_CIRC      (SPOOL_DIAMETER * 3.1416)  //The circumference of the spool is 35 * 3.14 = 109.956.
#define TPS             (SPOOL_CIRC / STEPS_PER_TURN)  //Stepper motor step pitch, minimum resolution: distance the cable is pulled per step: 0.053689mm



#define step_delay      1   //The waiting time (in microseconds) for each stepper motor step
#define TPD             300   //Turning wait time (milliseconds): Due to inertia, the pen will continue to move, so we will wait for the pen to come to a stop before moving again.


//The two motors rotate in opposite directions: 1 clockwise, -1 counterclockwise.
//Adjusting the input/output direction can vertically reverse the image.
#define M1_REEL_OUT     -1     //roll-out line. Default = 1
#define M1_REEL_IN      1    //roll-in line. Default = -1
#define M2_REEL_OUT     1    //roll-out line. Default = -1
#define M2_REEL_IN      -1     //roll-in line. Default = 1


static long laststep1, laststep2; //Current line length Pen position


#define X_SEPARATION  507           //The horizontal distance between the two ropes above each other (mm). Default = 507
#define LIMXMAX       ( X_SEPARATION*0.5)   //The x-axis maximum value is 0, which is centered on the canvas.
#define LIMXMIN       (-X_SEPARATION*0.5)   //x-axis minimum value

/* Vertical distance parameters: Positive values are below the drawing board, theoretically infinitely large as long as the drawing board is big enough; negative values are above the pen (before powering on).
	For detailed information, please refer to the documentation. https://github.com/shihaipeng03/Walldraw
*/
#define LIMYMAX         (-440)   //Maximum value on the y-axis, at the bottom of the drawing board. Default = -440
#define LIMYMIN         (440)    //The minimum y-axis value is the vertical distance from the fixed points of the top left and right lines on the drawing board to the pen. Default = 440
                //Measure and place the pen as accurately as possible; excessive error will result in distortion.
                //Decreasing the value makes the drawing appear taller and thinner, increasing the value makes the drawing appear shorter and wider.


//The angle parameters of the pen-lifting servo motor depend on the placement of the swing arm and require adjustment.
#define PEN_UP_ANGLE    95  //Lift the pen. Default = 60.
#define PEN_DOWN_ANGLE  70  //Put pen to paper. Default = 90.
//Proposal : Up = 100 & Down = 60
//Parameters that need to be adjusted. [ToDo]: Look for way to move them to txt file on SD Card =============================================


#define PEN_DOWN 1  //  Put pen to paper
#define PEN_UP 0    //  Lift the pen

struct point { 
  float x; 
  float y; 
  float z; 
};

struct point actuatorPos;


// plotter position.
static float posx;
static float posy;
static float posz;  // pen state
static float feed_rate = 0;

// Pen state (pen up, pen down).
static int ps;

/*The following are G-code communication parameters */
#define BAUD            (115200)    //Serial port speed, used for transmitting G-code or debugging, selectable 9600, 57600, 115200 or other common speeds.
#define MAX_BUF         (64)      //Serial port buffer size

// Serial comm reception
static int sofar;               // Serial buffer progress

static float mode_scale;   //Proportion

File myFile;

Servo pen;

TinyStepper_28BYJ_48 m1; //(7,8,9,10);  //The M1 L stepper motor's in 1~4 ports correspond to UNO 7 8 9 10.
TinyStepper_28BYJ_48 m2; //(2,3,5,6);  //The M2 R stepper motor's in 1~4 ports correspond to UNO 2 3 5 6.


//------------------------------------------------------------------------------
//Forward motion calculation - converting lengths L1 and L2 into XY coordinates
// Use the law of cosines， theta = acos((a*a+b*b-c*c)/(2*a*b));
//Find the angle between M1M2 and M1P, where P is the position of the pen.
void FK(float l1, float l2,float &x,float &y) {
  float a=l1 * TPS;
  float b=X_SEPARATION;
  float c=l2 * TPS;
  
   
  
  //Method 1
  float theta = acos((a*a+b*b-c*c)/(2.0*a*b));
  x = cos(theta)*l1 + LIMXMIN;
  y = sin(theta)*l1 + LIMYMIN;          

  //Method 2
/*   float theta = (a*a+b*b-c*c)/(2.0*a*b);
  x = theta*l1 + LIMXMIN;
  y = sqrt (1.0 - theta * theta ) * l1 + LIMYMIN;*/
}


//------------------------------------------------------------------------------
//Reverse motion - converting XY coordinates to lengths L1, L2
void IK(float x,float y,long &l1, long &l2) {
  float dy = y - LIMYMIN;
  float dx = x - LIMXMIN;
  l1 = round(sqrt(dx*dx+dy*dy) / TPS);
  dx = x - LIMXMAX;
  l2 = round(sqrt(dx*dx+dy*dy) / TPS);
}



//------------------------------------------------------------------------------
//pen status
void pen_state(int pen_st) {
  if(pen_st==PEN_DOWN) {
        ps=PEN_DOWN_ANGLE;
        // Serial.println("Pen down");
      } else {
        ps=PEN_UP_ANGLE;
        //Serial.println("Pen up");
      }
  pen.write(ps);
}


//
void pen_down()
{
  if (ps==PEN_UP_ANGLE)
  {
    ps=PEN_DOWN_ANGLE;
    pen.write(ps);
    delay(TPD);
    Serial.println("===================[PEN_DOWN] :: "+ String(PEN_DOWN_ANGLE) +" ==========================");
  }

}

void pen_up()
{
  if (ps==PEN_DOWN_ANGLE)
  {
    ps=PEN_UP_ANGLE;
    pen.write(ps);
    delay(TPD);
    Serial.println("===================[PEN_UP] :: "+ String(PEN_UP_ANGLE) +" ==========================");
  }

  
}

//------------------------------------------------------------------------------
//Debug code serial port output of machine status
void where() {
  Serial.print("X,Y=  ");
  Serial.print(posx);
  Serial.print(",");
  Serial.print(posy);
  Serial.print("\t");
  Serial.print("Lst1,Lst2=  ");
  Serial.print(laststep1);
  Serial.print(",");
  Serial.println(laststep2);
  Serial.println("");
}



//------------------------------------------------------------------------------
// returns angle of dy/dx as a value from 0...2PI
static float atan3(float dy, float dx) {
  float a = atan2(dy, dx);
  if (a < 0) a = (PI * 2.0) + a;
  return a;
}


//------------------------------------------------------------------------------
//draw arc
static void arc(float cx, float cy, float x, float y,  float dir) {
  // get radius
  float dx = posx - cx;
  float dy = posy - cy;
  float radius = sqrt(dx * dx + dy * dy);

  // find angle of arc (sweep)
  float angle1 = atan3(dy, dx);
  float angle2 = atan3(y - cy, x - cx);
  float theta = angle2 - angle1;

  if (dir > 0 && theta < 0) angle2 += 2 * PI;
  else if (dir < 0 && theta>0) angle1 += 2 * PI;

  // get length of arc
  // float circ=PI*2.0*radius;
  // float len=theta*circ/(PI*2.0);
  // simplifies to
  float len = abs(theta) * radius;

  int i, segments = floor(len / TPS);

  float nx, ny, nz, angle3, scale;

  for (i = 0; i < segments; ++i) {

    if (i==0) 
      pen_up();
    else
      pen_down();  
    scale = ((float)i) / ((float)segments);

    angle3 = (theta * scale) + angle1;
    nx = cx + cos(angle3) * radius;
    ny = cy + sin(angle3) * radius;
    // send it to the planner
    line_safe(nx, ny);
  }

  line_safe(x, y);
  pen_up();
}



//------------------------------------------------------------------------------
// instantly move the virtual plotter position
// does not validate if the move is valid
static void teleport(float x, float y) {
  posx = x;
  posy = y;
  long l1,l2;
  IK(posx, posy, l1, l2);
  laststep1 = l1;
  laststep2 = l2;
}


//==========================================================
//Reference — Slash Program
void moveto(float x,float y) {
  #ifdef VERBOSE
  Serial.println("Jump in line() function");
  Serial.print("x:");
  Serial.print(x);
  Serial.print(" y:");
  Serial.println(y);
  #endif

  long l1,l2;
  IK(x,y,l1,l2);
  long d1 = l1 - laststep1;
  long d2 = l2 - laststep2;

  #ifdef VERBOSE
  Serial.print("l1:");
  Serial.print(l1);
  Serial.print(" laststep1:");
  Serial.print(laststep1);
  Serial.print(" d1:");
  Serial.println(d1);
  Serial.print("l2:");
  Serial.print(l2);
  Serial.print(" laststep2:");
  Serial.print(laststep2);
  Serial.print(" d2:");
  Serial.println(d2);
  #endif

  long ad1=abs(d1);
  long ad2=abs(d2);
  int dir1=d1>0 ? M1_REEL_IN : M1_REEL_OUT;
  int dir2=d2>0 ? M2_REEL_IN : M2_REEL_OUT;
  long over=0;
  long i;


  if(ad1>ad2) {
    for(i=0;i<ad1;++i) {
      
      m1.moveRelativeInSteps(dir1);
      over+=ad2;
      if(over>=ad1) {
        over-=ad1;
        m2.moveRelativeInSteps(dir2);
      }
      delayMicroseconds(step_delay);
     }
  } 
  else {
    for(i=0;i<ad2;++i) {
      m2.moveRelativeInSteps(dir2);
      over+=ad1;
      if(over>=ad2) {
        over-=ad2;
        m1.moveRelativeInSteps(dir1);
      }
      delayMicroseconds(step_delay);
    }
  }

  laststep1=l1;
  laststep2=l2;
  posx=x;
  posy=y;

  
}

//------------------------------------------------------------------------------
//Long-distance movement will follow an arc trajectory, so cutting long lines into shorter lines maintains a straight shape.
static void line_safe(float x,float y) {
  // split up long lines to make them straighter
  float dx=x-posx;
  float dy=y-posy;

  float len=sqrt(dx*dx+dy*dy);
  
  if(len<=TPS) {
    moveto(x,y);
    return;
  }
  
  // too long!
  long pieces=floor(len/TPS);
  float x0=posx;
  float y0=posy;
  float a;
  for(long j=0;j<=pieces;++j) {
    a=(float)j/(float)pieces;

    moveto((x-x0)*a+x0,
         (y-y0)*a+y0);
  }
  moveto(x,y);
}





void line(float x,float y) 
{
  line_safe(x,y);
}



//********************************
//Original version of nc that only moves when both X and Y are present
// void nc(String st)
// {

//   String xx,yy,zz;
//   int ok=1;


//   st.toUpperCase();
  
//   float x,y,z;
//   int px,py,pz;

//   px = st.indexOf('X');
//   py = st.indexOf('Y');
//   pz = st.indexOf('Z');
  
//   if (px==-1 || py==-1) ok=0; 
//   if (pz==-1) 
//     {
//       pz=st.length();
//     }
//     else
//     {   
//       zz = st.substring(pz+1,st.length());
//       z  = zz.toFloat();
//       if (z>0)  pen_up();
//       if (z<=0) pen_down();
//     }

//   xx = st.substring(px+1,py);
//   yy = st.substring(py+1,pz);
  
  
  
//   xx.trim();//Indentation, remove trailing spaces*/
//   yy.trim();

//   if (ok) line(xx.toFloat(),yy.toFloat());
// }
//Version of nc that allows movement when either X or Y are present
void nc(String st)
{
  st.toUpperCase();

  String xx, yy, zz;

  int px = st.indexOf('X');
  int py = st.indexOf('Y');
  int pz = st.indexOf('Z');

  float z;  
  // Store the current values for X and Y
  float x = posx, y = posy;
  

  // Update X and Y if present.
  if (px >= 0){
    xx = st.substring(px + 1);
    xx.trim();
    x = xx.toFloat();
  }
    
  if (py >= 0){
    yy = st.substring(py + 1);
    yy.trim();
    y = yy.toFloat();
  }

  // Lift/Lower the pen
  if (pz==-1) {
    pz=st.length();
  } else {   
    zz = st.substring(pz+1,st.length());
    z  = zz.toFloat();
    if (z>0)  pen_up();
    if (z<=0) pen_down();
  }

  // Draw line if either X or Y is present.
  if (px >= 0 || py >= 0)
    line(x, y);
}
//**********************
void drawfile( String filename)
{

  String rd="";
  int line=0;
  char rr=0;
  Serial.print("[");
  Serial.print(filename);
  myFile = SD.open(filename);
  
  if (myFile) {
    Serial.println("] Opened");
    
    while (myFile.available()) {
      rr=myFile.read();
      
      if (rr == char(10)) 
       {
          line++;
          Serial.print("Run nc #");
          Serial.print(line);
          Serial.println(" : "+rd);
          nc(rd);
          rd="";
        }
       else
         rd+=rr;
        
    }
    
    myFile.close();
    
  }else{
    Serial.println("Open file error.");
  }
}



void setup() {
  // put your setup code here, to run once:
  Serial.begin(BAUD);
  m1.connectToPins(7,8,9,10);  //The M1 L stepper motor's in 1~4 ports correspond to UNO 7 8 9 10.
  m2.connectToPins(2,3,5,6);  //The M2 R stepper motor's in 1~4 ports correspond to UNO 2 3 5 6.
  m1.setSpeedInStepsPerSecond(10000);
  m1.setAccelerationInStepsPerSecondPerSecond(100000);
  m2.setSpeedInStepsPerSecond(10000);
  m2.setAccelerationInStepsPerSecondPerSecond(100000);


  //Pen-lifting servo
  pen.attach(A0);
  ps=PEN_UP_ANGLE;
  pen.write(ps);

  //Set the current pen position to 0,0
  teleport(0, 0);
  //Zoom ratio
  mode_scale = 1;

  if (!SD.begin(4)) {
    Serial.println("initialization SD failed!");
    while (1);
  }


  Serial.println("Test OK!");
}




void loop() {
 //Note that the filename on the card must match the program.
 
  drawfile("1.nc");  //1.nc is the filename of the Gcode file; you need to save the Gcode to your SD card.
	//For Apple systems, please rename the file to something like 1.txt, as the system may change the filename when copying the nc file.
  while(1);
}
