import cv2
import cv2.aruco as aruco
import os

def generate_10_apriltags(output_dir="apriltags"):
    # 1. Create the output directory if it doesn't exist
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)

    # 2. Select the AprilTag dictionary (36h11 is the standard)
    # Options: DICT_APRILTAG_16h5, DICT_APRILTAG_25h9, DICT_APRILTAG_36h10, DICT_APRILTAG_36h11
    tag_dict = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)

    print(f"Generating tags in '{output_dir}'...")

    # 3. Loop to generate 10 tags
    for tag_id in range(10):
        # generateImageMarker(dictionary, id, sidePixels, borderBits)
        # sidePixels: size of the image in pixels
        # borderBits: thickness of the black border (default is 1)
        tag_image = aruco.generateImageMarker(tag_dict, tag_id, 400, 1)

        # Save the file
        file_path = os.path.join(output_dir, f"apriltag_36h11_{tag_id}.png")
        cv2.imwrite(file_path, tag_image)
        
        print(f"Saved: {file_path}")

    print("Done!")

if __name__ == "__main__":
    generate_10_apriltags()