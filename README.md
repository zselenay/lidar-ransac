# 🛰️ LIDAR Data Filtering and Line Intersection Detection using RANSAC

## 📖 Project Description
This project processes **LIDAR sensor data** using the **RANSAC (Random Sample Consensus)** algorithm to:
- Detect and filter valid line segments in the environment.  
- Remove noisy or invalid data points.  
- Find the **intersection point** between two detected lines.  
- Calculate the **distance** and **angle** of that intersection relative to the robot positioned at the **(0,0)** coordinate.  
- Visualize all results using **GNUplot**.

---

## ⚙️ Features
- **RANSAC-based line detection** with 5000 random model trials.  
- **Automatic noise filtering** and outlier removal.  
- **Line length filtering** (lines longer than 4 meters are ignored).  
- **Intersection point calculation** between detected lines.  
- **Distance and angle measurement** from robot (0,0) to intersection.  
- **GNUplot visualization** of LIDAR points, detected lines, and intersection.  

---

## 🧩 Algorithm Overview
1. **Input LIDAR data**: read from a `.txt` or `.toml` file containing point coordinates (x, y).  
2. **Apply RANSAC**:
   - Randomly select 2 points.
   - Fit a line model.
   - Count inliers (points fitting the model).
   - Repeat **5000 times** to find the best-fitting line(s).
3. **Filter lines longer than 4 meters.**  
4. **Find intersection** between top two detected lines.  
5. **Calculate**:
   - Distance = √((x₂−x₁)² + (y₂−y₁)²)  
   - Angle = acos(|(v₁·v₂)| / (|v₁|×|v₂|))  
6. **Visualize** all results in **GNUplot**.

---

## 📊 Example Output
The program displays:
- Raw LIDAR points (gray)
- RANSAC-fitted lines (blue/red)
- Intersection point (green)
- Robot position (0,0)  
- Distance and angle values in terminal

---

## 🧠 Requirements
- **C (or C++)** compiler (e.g., GCC)
- **GNUplot**
- Standard libraries: `<math.h>`, `<stdio.h>`, `<stdlib.h>`, `<time.h>`

---

## ▶️ How to Run
1. Compile the program:
2. Run the executable:
3. The program will:
- Read LIDAR data from file
- Process using RANSAC
- Display intersection info
- Launch GNUplot visualization automatically
  
---

## 📁 Project Structure
├── ransac_lidar.c        # Main source code
├── lidar_data.txt        # Input LIDAR point data
├── output_data.txt       # Processed results (optional)
├── plot.gnu              # Gnuplot script
└── README.md             # Project description

---

## 👩‍💻 Author
Selenay Ökten
2nd Year Computer Engineering Student
Interested in Quantum AI, Robotics, and Perception Systems
   ```bash
   gcc ransac_lidar.c -o ransac_lidar -lm
