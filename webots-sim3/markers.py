import cv2
import pupil_apriltags as apriltag
import numpy as np

cam = cv2.VideoCapture(0)
if not cam.isOpened():
    cam = cv2.VideoCapture(1)
if not cam.isOpened():
    exit()

TAG_SIZE = 0.05  

finder = apriltag.Detector(families="tag36h11")



if __name__ == "__main__":
    while True:
        got, frame = cam.read()
        if not got:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape
        fx = fy = float(w)
        cx = float(w) / 2.0
        cy = float(h) / 2.0
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
        distc = np.zeros(5, dtype=np.float64)

        tags = finder.detect(
            gray,
            estimate_tag_pose=True,
            camera_params=(fx, fy, cx, cy),
            tag_size=TAG_SIZE
        )

        for tag in tags:
            for i in range(4):
                p1 = tuple(int(x) for x in tag.corners[i])
                p2 = tuple(int(x) for x in tag.corners[(i + 1) % 4])
                cv2.line(frame, p1, p2, (0, 255, 0), 2)

            cx_i, cy_i = (int(x) for x in tag.center)
            cv2.circle(frame, (cx_i, cy_i), 4, (0, 0, 255), -1)

            t = tag.pose_t.reshape(3).astype(float)
            R = np.array(tag.pose_R, dtype=np.float64)
            yaw = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))
            pitch = float(np.degrees(np.arctan2(-R[2, 0], np.sqrt(R[2, 1] ** 2 + R[2, 2] ** 2))))
            roll = float(np.degrees(np.arctan2(R[2, 1], R[2, 2])))
            dist_m = float(np.linalg.norm(t))

            rvec, _ = cv2.Rodrigues(R)
            axis_len = TAG_SIZE * 0.6
            obj = np.float32([[0, 0, 0], [0, 0, -axis_len]])
            imgpts, _ = cv2.projectPoints(obj, rvec, t, K, distc)
            o = tuple(int(round(v)) for v in imgpts[0].ravel())
            z = tuple(int(round(v)) for v in imgpts[1].ravel())
            cv2.arrowedLine(frame, o, z, (0, 0, 255), 3, tipLength=0.25)

            cv2.putText(frame, f"ID {tag.tag_id}", (cx_i + 10, cy_i - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
            cv2.putText(frame, f"x:{t[0]:.2f} y:{t[1]:.2f} z:{t[2]:.2f}", (cx_i + 10, cy_i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
            cv2.putText(frame, f"yaw:{yaw:.1f} pitch:{pitch:.1f} roll:{roll:.1f}", (cx_i + 10, cy_i + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.putText(frame, f"dist:{dist_m:.3f} m", (cx_i + 10, cy_i + 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 2)

        cv2.imshow("tag view", frame)
        if cv2.waitKey(1) == 27 or cv2.getWindowProperty("tag view", cv2.WND_PROP_VISIBLE) < 1:
            break

    cam.release()
    cv2.destroyAllWindows()
