
import cv2
img=cv2.imread(r"D:/src/repo/.DIODE/chychic/host/logs/ring_lab/user_c_pose_miss.png")
print(img.shape)
for name,(x0,y0,x1,y1) in {'pose_panel1':(14,27,1040,565),'pose_panel2':(14,27,1040,590)}.items():
    crop=img[y0:y1,x0:x1]
    # mask right UI? Just save
    cv2.imwrite(rf"D:/src/repo/.DIODE/chychic/host/tools/_dbg_{name}.png",crop)
    print(name,crop.shape)
