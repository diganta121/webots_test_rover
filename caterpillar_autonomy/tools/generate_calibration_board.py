from pathlib import Path
import argparse
from PIL import Image,ImageDraw
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A4
from reportlab.lib.utils import ImageReader

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--cols",type=int,default=9);p.add_argument("--rows",type=int,default=6)
    p.add_argument("--square-mm",type=float,default=18.0)
    p.add_argument("--pdf",default="calibration/Camera_Chessboard_A4.pdf")
    p.add_argument("--png",default="calibration/chessboard_9x6_18mm.png")
    a=p.parse_args()
    w=(a.cols+1)*a.square_mm;h=(a.rows+1)*a.square_mm
    if w>190 or h>270:raise SystemExit("Board too large for A4; reduce square-mm.")
    scale=5;im=Image.new("RGB",(int(w*scale),int(h*scale)),"white");d=ImageDraw.Draw(im)
    for y in range(a.rows+1):
        for x in range(a.cols+1):
            if (x+y)%2==0:d.rectangle((int(x*a.square_mm*scale),int(y*a.square_mm*scale),
                int((x+1)*a.square_mm*scale),int((y+1)*a.square_mm*scale)),fill="black")
    png=Path(a.png);png.parent.mkdir(parents=True,exist_ok=True);im.save(png,dpi=(300,300))
    pw,ph=A4;u=72/25.4;pdfpath=Path(a.pdf);pdfpath.parent.mkdir(parents=True,exist_ok=True)
    c=canvas.Canvas(str(pdfpath),pagesize=A4)
    c.drawImage(ImageReader(str(png)),(pw-w*u)/2,(ph-h*u)/2+10,width=w*u,height=h*u)
    c.setFont("Helvetica",9);c.drawCentredString(pw/2,18,
        f"OpenCV chessboard: {a.cols} x {a.rows} inner corners | square={a.square_mm:.1f} mm")
    c.showPage();c.save()
    print(f"Created {pdfpath} and {png}")
    print(f"Run: python tools/calibrate_camera.py --camera 0 --cols {a.cols} --rows {a.rows} --square-m {a.square_mm/1000:.3f}")

if __name__=="__main__":main()
