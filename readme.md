# varah-bot

## Launch Commands

* For launching 'Varah-Bot' in RVIZ

    ```bash
    roslaunch varah_pkg varah_bot_rviz.launch
    ```

    ![Varah - RVIZ](/varah_pkg/images/varah_rviz.png)

<br>

* For launching 'Varah-Bot' in Gazebo

    ```bash
    roslaunch varah_pkg varah_world_gazebo_spawn.launch
    ```

    ![Varah - Gazebo](/varah_pkg/images/varah_gazebo.png)

### Image Operations  

* **Resizing**: In context of image resizing, interpolation methods determine how new pixel values are calculated when resizing an image. Different methods have varying effects on image quality, sharpness, and smoothness. We use the `INTER_AREA` approach for resizing. It uses resampling using pixel area relation and is best for shrinking images as it avoids aliasing[^1].

* **Line/Edge Detection**: We introduce a slight degree of blur (here, Gaussian blur specificallt) as blurring an image before edge or line detection smooths out sharp intensity spikes so the detector highlights real boundaries instead of random pixel noise[^2].

## References:  

[^1]: Official OpenCV doumentation
![https://opencv.org/
resizing-and-rescaling-images-with-opencv/](https://opencv.org/
resizing-and-rescaling-images-with-opencv/)  

[^2]: Silva, M.A.S., Lucca, G., Marco-Detchart, C., Acosta, R., Dimuro, G.P. (2025). Impact of Blurring on Edge Detection Performance a Survey. In: González-Briones, A., et al. Highlights in Practical Applications of Agents, Multi-Agent Systems, and Digital Twins: The PAAMS Collection. PAAMS 2024. Communications in Computer and Information Science, vol 2149. Springer, Cham! [https://doi.org/10.1007/978-3-031-73058-0_15](https://doi.org/10.1007/978-3-031-73058-0_15).