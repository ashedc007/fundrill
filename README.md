# Quick Start to Fundrill CNC Drilling

_Warning: This code is very much experimental and could hurt your CNC. Use with extreme caution._

## Getting the Code
Download Fundrill into a folder and make sure the following files are present: fundrill.py, fundrill.gui and fundrill\_config.ini. Next, make sure the CNC and the camera are connected to the USB ports. Then edit the fundrill\_config.ini and customize it to your working environment.

![Installed camera](images/IMG_3292_small.JPG)

---

## Preparation
The program is then started by running the command 

```python
    python fundrill.py
```  


which would present the following screen:

![Start screen](images/start_screen.png)


The next step is to load the drill file via the *File, Open* menu. That should load the drill positions which should show in the left part of the screen.
![Full drill screen](images/drill_screen.png)

### Homing
With the drill file open, we can proceed to home the drill project. To help speed this up, it helps to change the **mm** setting shown to something larger. By using the jog buttons we can navigate the CNC to the desired home location. I prefer to use a small hole nearest to the bottom left corner for easy reference. With the home positioned, we can set it withing the CNC memory by first selecting the **set en** key, then clicking on the **Set Home** button. From this point on it is important not to move the CNC manually. Instead every movement should be done from the jog pad.

![Camera screen](images/cam_image.png)

### Calibration
With the home position set, we can now run the calibration of the project. This we do by selecting three points forming a large triangle. This will align the data from the file with the physical board. So therefore we select a hole on the left by clicking in it. The CNC will move to that position on the board, then we select the corresponding hole on the camera image on the right. We may need to help the CNC a bit with the jog buttons (*take caution not to move the CNC manually as this will completely misalign things*). Repeat this process for the other two points on the triangle.

### Verify
Once calibration is complete, we can now proceed to verify the drill holes. This we do by clicking on the verify button. This will run through each drill hole and verify the locations. If any locations fail to verify, we can select the location on the left and then click **check**. This will try and confirm that single hole. If that also fails, we can select **manual** the select the hole on the left and then centre it manually on the video image on the right.

On completing the verification process, we can proceed to click on **HOME** them click on **export** on the top left of the screen. This will export three files for the physical drilling process, which are:
 

**NB:** 
_It is ultra important to ensure that the CNC is set to **HOME** before exiting Fundrill, because the gcode files are located against that home location._

---

## Physical Drilling

The drilling is done using a g-code sender. In my case I use Flatcam, I also used UGS with no problems. The first file to load is the "check.gcode" file. The purpose of this file is to check that the spindle is properly centred to the drill holes. I run this on a few holes and manually turn the spindle to ensure that it's properly centred. Once satisfied that the spindle is properly positioned, HOME the CNC and proceed with the "mark.gcode" file.



