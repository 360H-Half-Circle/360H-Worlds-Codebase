#include "vex.h"
#include "string"
#include "functional"
#include "vector"

class Button {
  public:
    int x, y, width, height;
    std::string label;
    vex::color buttonColor;
    vex::color borderColor = vex::color(255, 255, 255);
    std::function<void()> callback;
    bool p;

    // Constructor to initialize the button
    Button(int x, int y, int w, int h, std::string text, vex::color col, std::function<void()> c) {
      this->x = x;
      this->y = y;
      this->width = w;
      this->height = h;
      this->label = text;
      this->buttonColor = col;
      this->callback = c;
      this->p = false;
    }

    void set_callback(std::function<void()> c) {
        callback = c;
    }

    void pressed();

    void drawRoundedRect(int radius, int w, int h, int xPos, int yPos, vex::color color);

    // Method to draw the button on the screen
    void draw(int radius = 10);

    // Method to check if the screen press is within the button bounds
    bool isPressed();
};