# Example of what might come in from "aruco"
data = "ID:4,9.0,2.0,3.4,1.3,0.3,0.4 ID:2,9.0,2.0,3.4,1.3,0.3,0.4 ID:5,9.0,2.0,3.4,1.3,0.3,0.4"
# Split tag records at "ID:"
datasp = data.split("ID:")
# Split each of those at comma
tagsp = [tag.split(",") for tag in datasp[1:]]    
# turn each of those little strings into a Float
tagspnum = [[float(x) for x in tag] for tag in tagsp]

# for each tag, turn the first number into an Int (tag ID)
# Then the next three into x,y,z 
# and the last three into rodrigues vector
# list version
tag_locs = [[int(x[0]), x[1:4], x[4:7]] for x in tagspnum]
print(tag_locs[0])
# Dictionary version
tag_locs_dict = [{"id":int(x[0]), "xyz":x[1:4], "rot":x[4:7]} for x in tagspnum]
print(tag_locs_dict[0])
print(tag_locs_dict[0]["xyz"])

# Convert one Rodrigues vector into a Rotation Matrix 
# (requires OpenCV: "cv2" package)
import cv2
import numpy as np
rotmat = cv2.Rodrigues(np.asarray(tag_locs_dict[0]["rot"]))
print(rotmat[0])