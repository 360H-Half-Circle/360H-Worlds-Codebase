#include "../custom/include/button.hpp"

void Button::drawRoundedRect(int radius, int w, int h, int xPos, int yPos, vex::color color) {
    // 1. Draw the "cross" (the inner rectangles)
    Brain.Screen.setPenColor(color);
    Brain.Screen.setFillColor(color);
    
    // Horizontal part
    Brain.Screen.drawRectangle(xPos + radius, yPos, w - (2 * radius), h);
    // Vertical part
    Brain.Screen.drawRectangle(xPos, yPos + radius, w, h - (2 * radius));

    // 2. Draw the 4 corner circles
    // Top-Left
    Brain.Screen.drawCircle(xPos + radius, yPos + radius, radius);
    // Top-Right
    Brain.Screen.drawCircle(xPos + w - radius, yPos + radius, radius);
    // Bottom-Left
    Brain.Screen.drawCircle(xPos + radius, yPos + h - radius, radius);
    // Bottom-Right
    Brain.Screen.drawCircle(xPos + w - radius, yPos + h - radius, radius);
}

// Method to draw the button on the screen
void Button::draw(int radius) {
    drawRoundedRect(radius, width + 6, height + 6, x, y, borderColor);
    drawRoundedRect(radius, width, height, x + 3, y + 3, buttonColor);

    // 3. Draw the text
    Brain.Screen.setPenColor(vex::color::white); // Make text visible
    Brain.Screen.printAt(x + 10, y + (height / 2) + 5, label.c_str());
}

void Button::pressed() {
    borderColor = buttonColor;
    p = true;
    draw();
    callback();
}

// Method to check if the screen press is within the button bounds
bool Button::isPressed() {
    if (Brain.Screen.pressing()) {
        if (Brain.Screen.xPosition() >= x && Brain.Screen.xPosition() <= (x + width) &&
            Brain.Screen.yPosition() >= y && Brain.Screen.yPosition() <= (y + height)) {
            return true;
        }
    } 

    borderColor = vex::color(255, 255, 255);
    if (p) draw();
    p = false;
    return false;
}