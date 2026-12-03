# Download AprilTag
Github repo used for downloading AprilTag models:
https://github.com/AprilRobotics/apriltag-imgs/tree/master/tag36h11

# To upscale AprilTag to fix blurry rendering
Install imagemagick:
sudo apt install imagemagick

Increase size (from ...finley_description/models/AprilTags):
convert tag36_11_00000.png -filter point -resize 1000x1000 tag36_11_00000.png 