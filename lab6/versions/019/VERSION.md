# Lab6 version019

Based on:015 locked hybrid engine. Git course/report submission is018, commit b4ccc673a8cf86b151fa7562212c423bcd187be6.
Status: WORKING

Goal: present recorded office flight with live SIFT image, animated3D body-pose view, GT-assisted estimated poses and relative errors.
Numerical estimator and initializers retained. C++ draws fixed-color correspondences into a separate image and publishes a source-stamped ROS image. GUI handshake precedes playback. Demo-only pacing uses previous-send timestamps to avoid catch-up bursts and supports pause. The non-demo evaluation path is unchanged.
Validation PASS: actual GUI full3890 source frames, 3889/3889 hybrid converged, independent full-reference comparison passes. Overlay/pose samples are timestamp aligned. GUI displayed3361 selected frames at13.475fps, computation252.507s. Image/error/3D layout visually checked from the actual window. Pause/resume and mid-runCtrl+C pass (3.92s cleanup), owned children gone. See build/FULL_DEMO_VERIFICATION.json and build/DEMO_VERIFICATION.json.
