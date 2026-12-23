BALANCING ROBOT   /   REV A   /   13 DEC 2026
Extract the folder and open BalancingRobot.PrjPcb in Altium Designer.
The binary SchDoc includes the symbols, pins, wires and local net labels.
Open it directly if you prefer. Use the PDF for the wiring key and verification steps.
Connections.csv lists one row per pin including the five deliberately open pads.
The design is a module wiring schematic for a prototype. No PCB footprints or
manufacturing outputs are defined. The physical order of U2 follows the photo.
U1 uses header.pin labels. Match pad names on U3, M1 and M2 instead of assuming a pin order.

U5, the protection on the 2S pack, F1, switches and VM capacitors are proposed additions.
R1/R2 are optional. Verify if the MPU board already has suitable pull-ups.
Verify the actual DRV8833 Mini before enabling motors. The vendor's EEP/ULT
descriptions are ambiguous. Keep both pads disconnected until checked.
If sleep has no onboard pull-up, the driver may remain asleep.
Do not connect an unverified pad to a supply or GPIO.

Validation performed on the binary file
* OLE container checked and decoded with two Altium readers.
* 15 symbols, 70 pins, 50 wire segments. All 65 connected pins were matched to
  the expected 22 named nets after resolving equal labels on the same sheet.
* Intentionally open: U2 XDA, XCL and INT. U3 EEP and ULT.
* No native Altium Designer compile or hardware bench test has been performed.
  Validate the project in Altium before use. Review the five open pins.
The schematic preview is rendered from the binary file. Font metrics may differ in Altium.

Design inputs
Tiva_Self_Balancing_Robot_BOM.xlsx, rows B01-B03, B15, P01 and P02
Tiva_Self_Balancing_Robot_Progress_Report_Updated.docx, sections 5.1-5.5
User photo of MPU-6050 breakout, VCC at the top
https://www.ti.com/lit/ug/spmu296/spmu296.pdf (Tables 2-3 through 2-6, pp. 20-22)
https://www.ti.com/lit/ds/symlink/tm4c123gh6pm.pdf (GPIOLOCK, GPIOCR and alternate functions)
https://www.ti.com/lit/ds/symlink/drv8833.pdf (bridge and sleep logic)
https://www.ti.com/lit/ds/symlink/lm2596.pdf (5 V operating conditions)
https://hshop.vn/mach-dieu-khien-dong-co-dc-mini-drv8833
https://hshop.vn/dong-co-dc-giamtoc-ga12-n20-encoder
