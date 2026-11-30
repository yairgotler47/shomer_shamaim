import cv2
import numpy as np

def sharpen_image(image):
    rows, cols = image.shape[:2]

    # gaussian kernel for sharpening
    gaussian_blur = cv2.GaussianBlur(image,(7,7),sigmaX=2)

    # sharpening using addWeighted()
    sharp1 = cv2.addWeighted(image,1.5,gaussian_blur,-0.5,0)
    sharp2 = cv2.addWeighted(image,3.5,gaussian_blur,-2.5,0)
    sharp3 = cv2.addWeighted(image,7.5,gaussian_blur,-6.5,0)
    # the addweight() method performs a linear comnbination of matrices
    # which is simple arithmetic operations for example the first function will
    # have the resultant matrix as image * 1.5 + gaussian_blur * (-0.5) + 0

    # showing the images
    # cv.imshow('sharp1',sharp1)
    # cv.imshow('sharp2',sharp2)
    # cv.imshow('sharp3',sharp3)
    # cv.imshow('original',image)
    # cv.waitKey(0)
    return sharp1

# object detection
def find_object_center(img, winname, flag):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    # values from find_hsv.py
    lower = np.array([37, 46, 0])
    upper = np.array([179, 255, 255])
    

    mask = cv2.inRange(hsv, lower, upper)
    mask = cv2.erode(mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)    # removes small white specks
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)   # fills small holes
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)    # removes small white specks
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)   # fills small holes

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if contours:
        c = max(contours, key=cv2.contourArea)
        ((x, y), radius) = cv2.minEnclosingCircle(c)
        if radius > 10 and cv2.contourArea(c)>200:
        if radius > 10 and cv2.contourArea(c)>200:
            center = (int(x), int(y))
            cv2.circle(img, center, int(radius), (0, 255, 0), 2)
            cv2.imshow(winname, img)
            cv2.waitKey(1)
            if flag:
                return x, y, img , radius
                return x, y, img , radius
            return x,y
    cv2.imshow(winname, img)
    cv2.waitKey(1)
    if flag:
        return None,None,None,None
        return None,None,None,None
    return None