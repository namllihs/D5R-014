 
import cv2
from picamera2 import Picamera2
from cvzone.ColorModule import ColorFinder
from libcamera import Transform

# Green detection test for D5R-014
# No motors or servos are controlled by this program.



# Create the colour finder
colour_finder = ColorFinder(trackBar=False)

# Configure the Pi Camera
picam2 = Picamera2()
config = picam2.create_preview_configuration(
    main={"size": (640, 480), "format": "RGB888"}, transform=Transform(vflip=True, hflip=True)
)
picam2.configure(config)

try:
    picam2.start()
    print("Camera started. Press Q to quit.")

    while True:
        # Capture a frame
        frame = picam2.capture_array()

        # Picamera2 RGB888 frames are commonly BGR-ordered
        # in the NumPy array on Raspberry Pi.
        # OpenCV can therefore process this frame directly.
        yellow_hsv ={
            
            "hmin": 15,
            "smin": 70,
            "vmin": 40,
            "hmax": 40,
            "smax": 255,
            "vmax": 255
        }
        
        

        # Detect yellow
        img_colour, mask = colour_finder.update(
            frame, yellow_hsv
        )

        # Ensure the mask is an 8-bit, single-channel image
        mask = cv2.convertScaleAbs(mask)

        # Find contours around detected green regions
        contours, hierarchy = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
)

        # Draw boxes around sufficiently large regions
        for contour in contours:
            area = cv2.contourArea(contour)

            if area > 500:
                x, y, w, h = cv2.boundingRect(contour)
                cx = x + w // 2
                cy = y + h // 2

                cv2.rectangle(
                    frame, (x, y), (x + w, y + h),
                    (0, 255, 0), 2
                )
                cv2.circle(
                    frame, (cx, cy), 5, (0, 0, 255), -1
                )
                cv2.putText(
                    frame, f"Yellow: ({cx}, {cy})",
                    (x, max(y - 10, 20)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 255, 0), 2
                )

                print(
                    f"Yellow detected: centre=({cx}, {cy}), "
                    f"area={area:.0f}"
                )

        # Display camera image and colour mask
        cv2.imshow("D5R-014 Yellow Detection", frame)
        cv2.imshow("Yellow Mask", mask)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

finally:
    cv2.destroyAllWindows()
    picam2.stop()
    picam2.close()
    print("Camera stopped. Test finished.")

