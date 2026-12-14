# varah-bot

## Launch Commands

* For launching line-follower "Varah" bot.

    ```bash
    roslaunch varah_pkg varah_line_follower.launch
    ```

    ![Varah and World](/varah_pkg/images/varah_in_world.png)

## Live Camera feed

You can also check the live camera feed from the topic `/varah/camera/image_raw` on your PC or mobile browser using the steps below:

* You need to have the `web-video-server` package installed on the host. For melodic:

    ```bash
    sudo apt-get update && sudo apt-get install -y ros-melodic-web-video-server
    ```

* Run the `web_video_server` using the command mentioned below. The default port is `8080`:

    ```bash
    rosrun web_video_server web_video_server
    ```

* Start the simulation:

    ```bash
    roslaunch varah_pkg varah_line_follower.launch
    ```

* The feed is available at below address. You can get you PC IP through the command `hostname -I`. The device where you are checking the feed should be connected to the same WLAN as the host PC.

    ```bash
    http://<PC_IP>:8080/stream?topic=/varah/camera/image_raw
    ```

## Image Operations  

* **Resizing**: In context of image resizing, interpolation methods determine how new pixel values are calculated when resizing an image. Different methods have varying effects on image quality, sharpness, and smoothness. We use the `INTER_AREA` approach for resizing. It uses resampling using pixel area relation and is best for shrinking images as it avoids aliasing[^1].

* **Line/Edge Detection**: We introduce a slight degree of blur (here, Gaussian blur specifically) as blurring an image before edge or line detection smooths out sharp intensity spikes so the detector highlights real boundaries instead of random pixel noise[^2].

## Navigation Strategy

The `move_bot()` of `/src/lane_detector.py` is responsible for navigation implementation. The main challenge in this project was to decide the steering of the **varah-bot** depending upon the marked lanes. We utilize the `cv2.moments()` to calculate features like area and centroids of our image frames. More about image moments can be read ![here](https://sbirchfield.github.io/cvintro/lessons/lesson05_moments.html).

We calculate the offset of the red lane's centroid from the centre of the frame. This helps us in deciding the next heading or direction for the robot. The speed of motions - linear/angular is proportional to the offset from the target. 

## Demo  

YouTube Demo Link: https://youtu.be/NIAwalseizw?si=flHxz1vEreThAbbN

![Demo](/varah_pkg/images/demo.gif)

## References

[^1]: Official OpenCV doumentation
![https://opencv.org/resizing-and-rescaling-images-with-opencv/](https://opencv.org/resizing-and-rescaling-images-with-opencv/)  

[^2]: Silva, M.A.S., Lucca, G., Marco-Detchart, C., Acosta, R., Dimuro, G.P. (2025). Impact of Blurring on Edge Detection Performance a Survey. In: González-Briones, A., et al. Highlights in Practical Applications of Agents, Multi-Agent Systems, and Digital Twins: The PAAMS Collection. PAAMS 2024. Communications in Computer and Information Science, vol 2149. Springer, Cham! [https://doi.org/10.1007/978-3-031-73058-0_15](https://doi.org/10.1007/978-3-031-73058-0_15).