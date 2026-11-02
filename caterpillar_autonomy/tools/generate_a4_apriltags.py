import argparse
from pathlib import Path
import cv2
from reportlab.pdfgen import canvas
from reportlab.lib.pagesizes import A4
from reportlab.lib.utils import ImageReader

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--ids",nargs="+",type=int,default=[0,2,1])
    p.add_argument("--size-mm",type=float,default=190.0)
    p.add_argument("--output",default="calibration/AprilTags_A4.pdf")
    p.add_argument("--png-dir",default="calibration/tags_png")
    a=p.parse_args()
    if not hasattr(cv2,"aruco"): raise SystemExit("Install opencv-contrib-python.")
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    pw,ph=A4; side=a.size_mm*72/25.4
    if side>pw-16*72/25.4: raise SystemExit("Tag does not fit A4 with margins.")
    out=Path(a.output);out.parent.mkdir(parents=True,exist_ok=True)
    pngdir=Path(a.png_dir);pngdir.mkdir(parents=True,exist_ok=True)
    pdf=canvas.Canvas(str(out),pagesize=A4)
    for tag_id in a.ids:
        if not 0<=tag_id<587: raise SystemExit(f"Invalid tag36h11 ID {tag_id}")
        im=cv2.aruco.generateImageMarker(dictionary,tag_id,1600,borderBits=1)
        fn=pngdir/f"tag36h11_id{tag_id}_{a.size_mm:.0f}mm.png";cv2.imwrite(str(fn),im)
        pdf.drawImage(ImageReader(str(fn)),(pw-side)/2,(ph-side)/2,width=side,height=side)
        pdf.setFont("Helvetica",8);pdf.drawCentredString(pw/2,14,
            f"AprilTag tag36h11 · ID {tag_id} · black square {a.size_mm:.1f} mm")
        pdf.showPage()
    pdf.save()
    print(f"Created {out}; configure mission.tag_size_m={a.size_mm/1000:.3f}")
    print("Print at Actual Size / 100%, not Fit to Page.")

if __name__=="__main__":main()
