/*
 * HTML and Javascript code
 */
const char body[] PROGMEM = R"===(<!DOCTYPE html>
<html>
  <body>
    <a href="/G">Turn GREEN</a><br>
    <a href="/R">Turn RED</a><br>
    <button type="button" onclick="hit()"> mybutton </button>
    <span id="somelabel">  </span> <br>
  </body>

  <script>
    function hit() {
      var xhttp = new XMLHttpRequest();
      xhttp.open("GET", "hit", true);
      xhttp.send();
    }

    setInterval(updateLabel, 1000); 
    function updateLabel() {
      var xhttp = new XMLHttpRequest();
      xhttp.onreadystatechange = function() {
        if (this.readyState == 4 && this.status == 200) {
          document.getElementById("somelabel").innerHTML = this.responseText;
         }
      };
      xhttp.open("GET", "LEDstate", true);
      xhttp.send();
     }
  </script>

)===";

