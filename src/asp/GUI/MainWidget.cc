// __BEGIN_LICENSE__
//  Copyright (c) 2006-2024, United States Government as represented by the
//  Administrator of the National Aeronautics and Space Administration. All
//  rights reserved.
//
//  The NGT platform is licensed under the Apache License, Version 2.0 (the
//  "License"); you may not use this file except in compliance with the
//  License. You may obtain a copy of the License at
//  https://www.apache.org/licenses/LICENSE-2.0
//
//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.
// __END_LICENSE__

// \file MainWidget.cc
// 
// TODO(oalexan1): Each layer must have just a dPoly, rather
// than a vector of them.
// TODO: Test with empty images and images having just one pixel.

#include <asp/GUI/MainWidget.h>
#include <asp/GUI/GuiConstants.h>
#include <asp/GUI/GuiGeom.h>
#include <asp/GUI/ChooseFilesDlg.h>
#include <asp/Core/StereoSettings.h>
#include <asp/GUI/WidgetMenuMgr.h>

#include <vw/Math/EulerAngles.h>
#include <vw/Image/Algorithms.h>
#include <vw/Core/RunOnce.h>
#include <vw/Cartography/GeoReferenceUtils.h>
#include <vw/Cartography/GeoTransform.h>
#include <vw/Cartography/shapeFile.h>
#include <vw/Geometry/geomUtils.h>
#include <vw/Core/Stopwatch.h>
#include <vw/Image/Manipulation.h>
#include <vw/Image/Statistics.h>
#include <vw/Image/Colormap.h> // colormaps supported by ASP

#include <qwt_point_data.h>
#include <QtGui>
#include <QtWidgets>
#include <QMenu>

#include <string>
#include <vector>
#include <memory>

using namespace vw;

namespace asp {

MainWidget::MainWidget(QWidget *parent,
                       vw::GdalWriteOptions const& opt,
                       int beg_image_id, int end_image_id, int base_image_id,
                       asp::AppData & app_data, // alias
                       std::string & output_prefix,     // will be aliased
                       asp::MatchPointMgr & match_mgr,
                       ChooseFilesDlg * chooseFiles,
                       bool & allowMultipleSelections):
    QwtScaleWidget(parent),
    WidgetBase(beg_image_id, end_image_id, base_image_id, app_data),
    m_opt(opt), m_chooseFiles(chooseFiles),
    m_output_prefix(output_prefix), // alias
    m_match_mgr(match_mgr),
    m_allowMultipleSelections(allowMultipleSelections),
    m_can_emit_zoom_all_signal(false),
    m_polyEditMode(false), m_polyLayerIndex(beg_image_id),
    m_pixelTol(6), m_backgroundColor(QColor(asp::stereo_settings().background.c_str())),
    m_lineWidth(2), m_polyColor("green"),
    m_firstPaintEvent(false),
    m_emptyRubberBand(QRect(0,0,0,0)), m_rubberBand(QRect(0,0,0,0)),
    m_cropWinMode(false),
    m_mousePrsX(0), m_mousePrsY(0),
    m_zoomTimer(new QTimer(this)), m_accumulatedZoomTicks(0.0) { 

  connect(m_zoomTimer, &QTimer::timeout, this, &MainWidget::handleZoomTimeout);
  m_zoomTimer->setSingleShot(true); // Ensure it only fires once per debounce period

  installEventFilter(this);
  this->setMouseTracking(true);

  // Set the size policy that the widget can grow or shrink and still
  // be useful.
  this->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  this->setFocusPolicy(Qt::ClickFocus);

  // Read the images. Find the box that will contain all of them.
  // If we use georef, that box is in projected point units
  // of the first image.
  // Also set up the image GeoReference transforms for each image
  // in both directions.
  int num_images = app_data.images.size();
  m_filesOrder.resize(num_images);

  // Each image can be hillshaded independently of the other ones
  m_hillshade.azimuth   = asp::stereo_settings().hillshade_azimuth;
  m_hillshade.elevation = asp::stereo_settings().hillshade_elevation;

  // Image threshold (struct defaults handle initialization)

  MainWidget::maybeGenHillshade();

  // Set data per image
  for (int i = 0; i < num_images; i++) {

    m_filesOrder[i] = i; // start by keeping the order of files being read

    bool in_range = (m_beg_image_id <= i && i < m_end_image_id);
    if (!in_range)
      continue;

    // Don't load the files the user wants hidden in preview mode
    // This won't play nice with georefs or with images
    // with different sizes, or likely with polygons.
    bool delay = !asp::stereo_settings().nvm.empty() || asp::stereo_settings().preview;
    if (m_chooseFiles && m_chooseFiles->isHidden(app_data.images[i].name) && delay)
      continue;

    // Load if not loaded so far
    app_data.images[i].load();

    if (app_data.use_georef && !app_data.images[i].has_georef) {
      popUp("No georeference present in: " + app_data.images[i].name + ".");
      vw_throw(ArgumentErr() << "Missing georeference.\n");
    }

    // Grow the world box to fit all the images
    BBox2 B = app_data.worldBox(i);
    m_world_box.grow(B);

    // The first existing vector layer in the current widget becomes
    // the one we draw on.  Otherwise we keep m_polyLayerIndex at
    // m_beg_image_id so we store any new polygons in
    // app_data.images[m_beg_image_id].
    if (app_data.images[i].m_isPoly && m_polyLayerIndex == m_beg_image_id)
      m_polyLayerIndex = i;

  } // end iterating over the images

  if (!asp::stereo_settings().zoom_proj_win.empty()) {
    // Zoom to desired win. Later, once we know the window
    // size, this region's dimensions will be adjusted to have
    // correct aspect ratio.
    BBox2 proj_win = asp::stereo_settings().zoom_proj_win, image_box;
    if (app_data.images[m_base_image_id].isPolyOrCsv())
      image_box = proj_win;
    else
      image_box = app_data.images[m_base_image_id].georef.point_to_pixel_bbox(proj_win);

    m_current_view = app_data.image2world_trans(image_box, m_base_image_id);
  }

  // To do: Warn the user if some images have georef while others don't.

  // Choose which files to hide/show in the GUI. In previewOrSideBySideWithDialog()
  // mode, see MainWindow() for alternative functionality which requires
  // redrawing the layout.
  if (m_chooseFiles && !previewOrSideBySideWithDialog()) {
    // When the user clicks on a table entry, say by modifying a
    // checkbox, update the display.
    QObject::connect(m_chooseFiles->getFilesTable(), SIGNAL(cellClicked(int, int)),
                      this, SLOT(showFilesChosenByUser(int, int)));

    m_chooseFiles->getFilesTable()->setContextMenuPolicy(Qt::CustomContextMenu);
    QObject::connect(m_chooseFiles->getFilesTable(),
                     SIGNAL(customContextMenuRequested(QPoint)),
                     this, SLOT(customMenuRequested(QPoint)));
  }

  if (m_chooseFiles && !sideBySideWithDialog()) {
    // When the user clicks on the table header on top to show or hide all
    // When sideBySideWithDialog() is on, do not let every widget trigger this,
    // it will be done instead from the parent window.
    QObject::connect(m_chooseFiles->getFilesTable()->horizontalHeader(),
                      SIGNAL(sectionClicked(int)), this, SLOT(hideShowAll_widgetVersion()));
  }
  
  // Initialize the menu manager
  m_wid_menu_mgr = std::unique_ptr<WidgetMenuMgr>(new WidgetMenuMgr(this));
} // End constructor

MainWidget::~MainWidget() {
}

bool MainWidget::eventFilter(QObject *obj, QEvent *E) {
  return QWidget::eventFilter(obj, E);
}

// What will happen when the user right-clicks on the table
// listing the files.
void MainWidget::customMenuRequested(QPoint pos) {

  // Process user's choice from m_chooseFiles.
  if (!m_chooseFiles)
    return;

  QTableWidget * filesTable = m_chooseFiles->getFilesTable();

  // Determine which row of the table the user clicked on
  QModelIndex tablePos = filesTable->indexAt(pos);
  int imageIndex = tablePos.row();

  // Form the menu, passing the image index explicitly
  QMenu *menu = m_wid_menu_mgr->formCustomMenu(this, imageIndex);

  menu->exec(filesTable->mapToGlobal(pos));
}

void MainWidget::showFilesChosenByUser(int rowClicked, int columnClicked) {

  // Process user's choice from m_chooseFiles.
  if (!m_chooseFiles)
    return;

  QTableWidget * filesTable = m_chooseFiles->getFilesTable();

  // If we did not click on the checkbox, but on the image name,
  // make it checked
  if (columnClicked > 0) {
    QTableWidgetItem *item = filesTable->item(rowClicked, 0);
    item->setCheckState(Qt::Checked);
  }

  // If we just checked a certain image, it will be shown on top of the other ones.
  QTableWidgetItem *item = filesTable->item(rowClicked, 0);
  if (item->checkState() == Qt::Checked) {
    bringImageOnTop(rowClicked);
  }

  // If we clicked on the image name, zoom to it.
  if (columnClicked > 0) {
    // I could not use this functionality from a double click event.
    MainWidget::zoomToImageInTableCell(rowClicked, columnClicked);
  } else {
    refreshPixmap();
  }

  return;
}

void MainWidget::zoomToImageInTableCell(int rowClicked, int columnClicked) {
  zoomToImage(rowClicked);
}

void MainWidget::hideShowAll_widgetVersion() {

  if (sideBySideWithDialog()) {
    // The function hideShowAll_windowVersion() will be called, as
    // the layout and all widgets need to be recreated.
    return;
  }

  // Process user's choice from m_chooseFiles.
  if (!m_chooseFiles)
    return;

  m_chooseFiles->hideShowAll();

  // In either case, reset the order in which the images are displayed
  int num_images = app_data.images.size();
  m_filesOrder.resize(num_images);
  for (int i = 0; i < num_images; i++)
    m_filesOrder[i] = i;

  refreshPixmap();
}

vw::BBox2 MainWidget::worldBox() const {
  return m_world_box;
}

void MainWidget::setWorldBox(vw::BBox2 const& world_box) {
  m_world_box = world_box;
}

// Zoom to show each image fully.
void MainWidget::sizeToFit() {

  double aspect = double(m_window_width) / m_window_height;
  m_current_view = vw::expandBoxToRatio(m_world_box, aspect);

  // If this is the first time we draw the image, so right when
  // we started, invoke update() which will invoke paintEvent().
  // That one will not only call refreshPixmap() but will
  // also mark that it did so. This is a bit confusing, but it is
  // necessary since otherwise Qt will first call this function,
  // invoking refreshPixmap(), then will call update() one more time
  // invoking needlessly refreshPixmap() again, which is expensive.
  if (m_firstPaintEvent) {
    update();
  } else {
    refreshPixmap();
  }
}

void MainWidget::viewUnthreshImages() {
  for (int image_iter = m_beg_image_id; image_iter < m_end_image_id; image_iter++)
    app_data.images[image_iter].m_display_mode = REGULAR_VIEW;

  refreshPixmap();
}

// The region that is currently viewable, in the first image pixel domain
BBox2 MainWidget::firstImagePixelBox() const{

  if (app_data.images.size() == 0) {
    // Must never happen
    vw_out() << "Did not expect no images!";
    vw_throw(ArgumentErr() << "Did not expect no images.\n");
  }
  return app_data.world2image_trans(m_current_view, m_beg_image_id);
}

// The current image box in world coordinates
BBox2 MainWidget::firstImageWorldBox(BBox2 const& image_box) const{
  if (app_data.images.size() == 0) {
    // Must never happen
    vw_out() << "Did not expect no images!";
    vw_throw(ArgumentErr() << "Did not expect no images.\n");
  }
  return app_data.image2world_trans(image_box, m_beg_image_id);
}

void MainWidget::viewThreshImages(bool refresh_pixmap) {

  int num_non_poly_images = 0;
  int num_images = app_data.images.size();
  for (int image_iter = m_beg_image_id; image_iter < m_end_image_id; image_iter++) {
    if (!app_data.images[image_iter].m_isPoly && !app_data.images[image_iter].m_isCsv)
      num_non_poly_images++;
  }

  if (num_non_poly_images > 1) {
    if (std::isnan(asp::stereo_settings().nodata_value))
      popUp("Must have just one image in each window to view thresholded images.");
    else
      popUp("Must have just one image in each window to use the nodata option.");

    for (int image_iter = m_beg_image_id; image_iter < m_end_image_id; image_iter++)
      app_data.images[image_iter].m_display_mode = REGULAR_VIEW;

    refreshPixmap();
    return;
  }

  // Create the thresholded images and save them to disk. We have to do it each
  // time as perhaps the image threshold changed.
  for (int image_iter = m_beg_image_id; image_iter < m_end_image_id; image_iter++) {
    std::string input_file = app_data.images[image_iter].name;

    if (app_data.images[image_iter].isPolyOrCsv())
      continue;

    double nodata_val = -std::numeric_limits<double>::max();
    vw::read_nodata_val(input_file, nodata_val);

    // Do not use max(nodata_val, thresh) as sometimes nodata_val can be larger than data
    nodata_val = m_threshold.value;
    int num_channels = app_data.images[image_iter].img().planes();

    if (num_channels != 1) {
      popUp("Thresholding makes sense only for single-channel images.");
      app_data.images[image_iter].m_display_mode = REGULAR_VIEW;
      return;
    }

    app_data.images[image_iter].m_display_mode = THRESHOLDED_VIEW;
    ImageViewRef<double> thresh_image
      = apply_mask(create_mask_less_or_equal(DiskImageView<double>(input_file),
                                              nodata_val), nodata_val);

    // TODO(oalexan1): Need to do something like in write_hillshade()
    // so that we don't have to always re-write the thresholded image.
    std::string suffix = "_thresh.tif";
    bool has_nodata = true;
    std::string thresholded_file
      = write_in_orig_or_curr_dir(m_opt,
                                  thresh_image, input_file, suffix,
                                  app_data.images[image_iter].has_georef,
                                  app_data.images[image_iter].georef,
                                  has_nodata, nodata_val);

    // Read it back right away
    app_data.images[image_iter].m_variants[THRESHOLDED_VIEW].loaded = false; // force reload
    app_data.images[image_iter].read(thresholded_file, m_opt, THRESHOLDED_VIEW);
    temporary_files().files.insert(thresholded_file);
  }

  // We may not want to refresh the pixmap right away if we are going to
  // update the GUI anyway in proper time
  if (refresh_pixmap)
    refreshPixmap();
}

void MainWidget::maybeGenHillshade() {

  int num_images = app_data.images.size();

  // Create the hillshaded images and save them to disk. We have to do
  // it each time as perhaps the hillshade parameters changed.
  for (int image_iter = m_beg_image_id; image_iter < m_end_image_id; image_iter++) {

    // The hillshade is the shade source for both the plain hillshade view and
    // the color-hillshade view.
    asp::DisplayMode orig_mode = app_data.images[image_iter].m_display_mode;
    if (orig_mode != HILLSHADED_VIEW && orig_mode != HILLSHADE_COLORIZED_VIEW)
      continue;

    if (app_data.images[image_iter].name.find("_CMAP.tif") != std::string::npos) {
      app_data.images[image_iter].m_display_mode = REGULAR_VIEW;
      continue; // silently ignore colormap images
    }

    // Cannot hillshade a polygon or xyz data
    if (app_data.images[image_iter].isPolyOrCsv()) {
      app_data.images[image_iter].m_display_mode = REGULAR_VIEW;
      continue;
    }

    if (!app_data.images[image_iter].has_georef) {
      popUp("Hill-shading requires georeferenced images.");
      app_data.images[image_iter].m_display_mode = REGULAR_VIEW;
      return;
    }

    std::string input_file = app_data.images[image_iter].name;
    int num_channels = app_data.images[image_iter].img().planes();
    if (num_channels != 1) {
      // Turn off hillshade mode for all images which don't support it,
      // or else this error will keep on coming up
      for (int iter2 = 0; iter2 < num_images; iter2++) {
        int num_channels2 = app_data.images[iter2].img().planes();
        if (num_channels2 != 1) {
          // TODO(oalexan1): Do we need a lock here?
          app_data.images[iter2].m_display_mode = REGULAR_VIEW;
        }
      }

      // TODO(oalexan1): This warning still shows up many times
      // the images are side-by-side
      popUp("Hill-shading makes sense only for single-channel images.");
      continue;
    }

    // Save the hillshaded images to disk (unless it already exists)
    std::string hillshaded_file;
    bool have_gui = true;
    bool success = write_hillshade(m_opt,
                                    have_gui,
                                    m_hillshade.azimuth,
                                    m_hillshade.elevation,
                                    input_file, hillshaded_file);

    if (!success) {
      app_data.images[image_iter].m_display_mode = REGULAR_VIEW;
      return;
    }

    app_data.images[image_iter].read(hillshaded_file, m_opt, HILLSHADED_VIEW);
    temporary_files().files.insert(hillshaded_file);

    // read() set the mode to HILLSHADED_VIEW. For color-hillshade, restore it,
    // as the hillshade is only the shade source.
    if (orig_mode == HILLSHADE_COLORIZED_VIEW)
      app_data.images[image_iter].m_display_mode = HILLSHADE_COLORIZED_VIEW;
  }
}

// Allow the user to select multiple windows.
void MainWidget::allowMultipleSelections() {
  m_allowMultipleSelections = !m_allowMultipleSelections;
  m_wid_menu_mgr->m_allowMultipleSelections_action->setChecked(m_allowMultipleSelections);
  if (!m_allowMultipleSelections) {
    m_selectionRectangles.clear();
    refreshPixmap();
  }
}

// This is reached with right-click from the list of images on the left
void MainWidget::toggleHillshadeFromImageList(int imageIndex) {
  if (app_data.images[imageIndex].m_display_mode == HILLSHADED_VIEW)
    app_data.images[imageIndex].m_display_mode = REGULAR_VIEW;
  else
    app_data.images[imageIndex].m_display_mode = HILLSHADED_VIEW;

  // We will assume if the user wants to see the hillshade
  // status of this image change, he'll also want it on top.
  bringImageOnTop(imageIndex);

  refreshHillshade();
}

// This is reached with right-click from the image itself
void MainWidget::toggleHillshadeImageRightClick() {
  for (int image_iter = m_beg_image_id; image_iter < m_end_image_id; image_iter++) {
    if (app_data.images[image_iter].m_display_mode == HILLSHADED_VIEW)
      app_data.images[image_iter].m_display_mode = REGULAR_VIEW;
    else if (app_data.images[image_iter].m_display_mode != HILLSHADED_VIEW)
      app_data.images[image_iter].m_display_mode = HILLSHADED_VIEW;
  }

  refreshHillshade();
}

void MainWidget::refreshHillshade() {
  m_threshold.calcMode = false;
  MainWidget::maybeGenHillshade();

  refreshPixmap();
}

void MainWidget::zoomToImage(int imageIndex) {

  // We will assume if the user wants to zoom to this image,
  // it should be on top.
  bringImageOnTop(imageIndex);

  // Set the view window to be the region encompassing the image
  BBox2 world_box = app_data.worldBox(imageIndex);
  double aspect = double(m_window_width) / m_window_height;
  m_current_view = vw::expandBoxToRatio(world_box, aspect);

  // Redraw in the computed window
  refreshPixmap();
}

void MainWidget::bringImageOnTopSlot(int imageIndex) {
  bringImageOnTop(imageIndex);
  refreshPixmap();
}

void MainWidget::pushImageToBottomSlot(int imageIndex) {
  pushImageToBottom(imageIndex);
  refreshPixmap();
}

// Set the display mode for the images in this widget. The regular, hillshaded,
// colorized, and color-hillshaded modes are mutually exclusive. Colorization is
// done on the fly (so it responds to --min/--max); the hillshade is generated
// on disk and read from a pyramid by refreshHillshade().
void MainWidget::setDisplayMode(asp::DisplayMode mode) {
  bool colorize = (mode == COLORIZED_VIEW || mode == HILLSHADE_COLORIZED_VIEW);
  for (int image_iter = m_beg_image_id; image_iter < m_end_image_id; image_iter++) {
    if (app_data.images[image_iter].isPolyOrCsv())
      continue;
    app_data.images[image_iter].m_display_mode = mode;
    app_data.images[image_iter].colorize = colorize;
    if (colorize && app_data.images[image_iter].colormap.empty())
      app_data.images[image_iter].colormap = "binary-red-blue";
  }
  refreshHillshade(); // generates the hillshade pyramid if needed, then refreshes
}

// Ensure the current image is displayed. Note that this on its own
// does not refresh the view as refreshPixmap() is not called.
void MainWidget::showImage(std::string const& image_name) {

  if (!m_chooseFiles)
    return;

  m_chooseFiles->unhide(image_name);
}

// The image with the given index will be on top when shown.
void MainWidget::bringImageOnTop(int image_index) {
  auto it = std::find(m_filesOrder.begin(), m_filesOrder.end(), image_index);
  if (it != m_filesOrder.end()) {
    m_filesOrder.erase(it);
    m_filesOrder.push_back(image_index); // show last, so on top
  }

  // The image should be visible
  MainWidget::showImage(app_data.images[image_index].name);
}

// The image with the given index will be on top when shown.
void MainWidget::pushImageToBottom(int image_index) {
  auto it = std::find(m_filesOrder.begin(), m_filesOrder.end(), image_index);
  if (it != m_filesOrder.end()) {
    m_filesOrder.erase(it);
    m_filesOrder.insert(m_filesOrder.begin(), image_index); // show first, so at the bottom
  }

  // The image should be visible
  MainWidget::showImage(app_data.images[image_index].name);
}

// Convert the crop window to original pixel coordinates from
// pixel coordinates on the screen.
// TODO: Make screen2world() do it, to take an input a QRect (or BBox2)
// and return as output the converted box.
bool MainWidget::get_crop_win(QRect & win) {

  // This pop-up will be shown when the user attempts to run stereo from
  // the gui.
  if (m_end_image_id - m_beg_image_id != 1) {
    popUp("Must have just one image in each window to be able to select "
          "regions for stereo.");
    m_cropWinMode = false;
    m_rubberBand = m_emptyRubberBand;
    m_stereoCropWin = BBox2();
    refreshPixmap();
    return false;
  }

  if (m_stereoCropWin.empty()) {
    popUp("No valid region for stereo is present. Regions can be selected "
          "with Control-Mouse in each image.");
    return false;
  }

  BBox2i P = pixelsInBox(app_data.world2image_trans(m_stereoCropWin, m_beg_image_id));
  if (P.empty()) {
    popUp("The region selected for stereo contains no pixel centers.");
    return false;
  }
  win = QRect(P.min().x(), P.min().y(), P.width(), P.height());
  return true;
}

void MainWidget::zoom(double scale) {

  updateCurrentMousePosition();
  scale = std::max(1e-8, scale);
  vw::BBox2 current_view = (m_current_view - m_curr_world_pos) / scale + m_curr_world_pos;

  if (!current_view.empty()) {
    // Check to make sure we haven't hit our zoom limits.
    m_current_view = current_view;
    m_can_emit_zoom_all_signal = true;
    refreshPixmap();
  }
}

void MainWidget::resizeEvent(QResizeEvent*) {
  QRect v = this->geometry();
  m_window_width  = std::max(v.width(), 1);
  m_window_height = std::max(v.height(), 1);

  // If we already have a view, keep it but adjust it a bit if the
  // window aspect ratio changed as result of resizing. The
  // corresponding pixel box will be computed automatically.
  double ratio = double(m_window_width) / double(m_window_height);
  if (m_current_view.empty())
    m_current_view = vw::expandBoxToRatio(m_world_box, ratio);
  else
    m_current_view = vw::expandBoxToRatio(m_current_view, ratio);

  if (m_firstPaintEvent) {
    // Avoid calling refreshPixmap() in this case, as resizeEvent()
    // will be followed anyway by paintEvent(), will call
    // refreshPixmap(). Otherwise work gets duplicated which affects
    // rendering speed.
    return;
  }

  // This is necessary, otherwise the image won't be redrawn
  refreshPixmap();

  return;
}

// Transform an image taking into account the georeference.
void MainWidget::renderGeoreferencedImage(double scale_out,
                                          int image_index,
                                          QPainter* paint,
                                          bool has_csv,
                                          QImage const& sourceImage,
                                          BBox2i const& screen_box,
                                          BBox2i const& region_out,
                                          ImageView<int> & drawn_already,
                                          bool skip_drawn) {

  // Create a QImage object to store the transformed image. Fill it transparent,
  // so unmapped and nodata pixels let the images below show through when this
  // one is drawn with less than full opacity.
  QImage transformedImage = QImage(screen_box.width(), screen_box.height(),
                                   QImage::Format_ARGB32_Premultiplied);
  transformedImage.fill(Qt::transparent);
  
  // TODO(oalexan1): Cache the last 10 images to not recompute them all the time
  // when toggling images on and off.
  
  // The world2image call can be very expensive. Tabulate it with sampling,
  // and then invoke it using bicubic interpolation.
  // This is a speedup.
  // TODO(oalexan1): Factor out this logic.
  // TODO(oalexan1): This should happen just once per given screen box. So toggling an
  // image on and off should not require recomputing this.
  int rate = 5;
  int cols = screen_box.max().x()/rate + 2 + vw::BicubicInterpolation::pixel_buffer;
  int rows = screen_box.max().y()/rate + 2 + vw::BicubicInterpolation::pixel_buffer;
  ImageView<Vector2> screen2world_cache(cols, rows);
  bool can_cache = true;
  #pragma omp parallel for
  for (int col = 0; col < cols; col++) {
    for (int row = 0; row < rows; row++) {
      Vector2 screen_pt(col*rate, row*rate);
      Vector2 world_pt = screen2world(screen_pt);
      Vector2 p;
      try {
        p = app_data.world2image_trans(world_pt, image_index);
      } catch (...) {
        // Something went wrong, the results won't be reliable
        #pragma omp critical
        can_cache = false;
      }
      screen2world_cache(col, row) = p;
    }
  }
  
  // Create bicubic interpolator
  ImageViewRef<Vector2> screen2world_cache_interp
    = interpolate(screen2world_cache, BicubicInterpolation(), ConstantEdgeExtension());

  // Initialize all pixels to transparent
  for (int col = 0; col < transformedImage.width(); col++) {
    for (int row = 0; row < transformedImage.height(); row++) {
      transformedImage.setPixel(col, row, QColor(0, 0, 0, 0).rgba());
    }
  }

  #pragma omp parallel for
  for (int x = screen_box.min().x(); x < screen_box.max().x(); x++) {
    for (int y = screen_box.min().y(); y < screen_box.max().y(); y++) {

      // Skip pixels that were already drawn (a speedup for opaque overlays).
      // Disabled when blending with opacity, so lower images show through.
      // Cannot handle csv files.
      if (skip_drawn && drawn_already(x, y) != 0 && !has_csv)
        continue;

      // p is in pixel coordinates of image i. Sample the screen pixel at its
      // center, as polygons and matches are drawn at continuous coordinates.
      Vector2 p;
      if (can_cache) {
        double col = (x + 0.5)/double(rate);
        double row = (y + 0.5)/double(rate);
        p = screen2world_cache_interp(col, row);
      } else {
        // Convert from a pixel as seen on screen to the world coordinate system
        Vector2 world_pt = screen2world(Vector2(x + 0.5, y + 0.5));

        try {
          p = app_data.world2image_trans(world_pt, image_index);
        } catch (const std::exception& e) {
          continue;
        }
      }

      // Pixel (i, j) has its center at (i, j) and spans [i - 0.5, i + 0.5].
      // A pixel at the subsampled level covers scale_out full-res pixels.
      p = floor((p + Vector2(0.5, 0.5))/scale_out);

      int px = p.x() - region_out.min().x();
      int py = p.y() - region_out.min().y();
      if (px < 0 || py < 0 || px >= sourceImage.width() || py >= sourceImage.height())
        continue;

      // Skip only transparent pixels (nodata). Do not skip black pixels: black
      // is valid data (for example, steep shadowed areas in a hillshade, or the
      // low end of a colormap). Nodata is conveyed by transparency, not color.
      // Use pixelColor(), not pixel(): QColor(QRgb) would force alpha to 255 and
      // lose the transparency.
      QColor color = sourceImage.pixelColor(px, py);
      if (color.alpha() == 0)
        continue;

      transformedImage.setPixel(x-screen_box.min().x(),
                                y-screen_box.min().y(),
                                color.rgba());

      // Flag this as drawn. No need to protect this with a lock.
      // TODO(oalexan1): Account here for hasCsv, as then this
      // logic does not work.
      if (!has_csv)
        drawn_already(x, y) = 1;
    }
  }

  // Send the QImage object to the painter
  QRect rect(screen_box.min().x(), screen_box.min().y(),
             screen_box.width(), screen_box.height());
  paint->drawImage(rect, transformedImage);
}

// Build a colormap from a colormap style string. Falls back to
// "binary-red-blue" if the style is not recognized.
vw::Colormap buildColormap(std::string const& colormap_style) {
  std::map<float, vw::Vector3u> lut_map;
  try {
    vw::parseColorStyle(colormap_style, lut_map);
  } catch (...) {
    vw::parseColorStyle("binary-red-blue", lut_map);
  }
  return vw::Colormap(lut_map);
}

// Multiply an on-the-fly colorized image by a grayscale hillshade to form a
// color-hillshade. The color image carries the transparency (from nodata);
// the hillshade only modulates the intensity. Both clips are at the same
// pyramid level and cover the same region, so they have the same size.
QImage colorHillshade(QImage const& color_img, QImage const& shade_img) {
  int cols = color_img.width(), rows = color_img.height();
  QImage out(cols, rows, QImage::Format_ARGB32_Premultiplied);
  bool same_size = (shade_img.width() == cols && shade_img.height() == rows);
  QRgb transparent = QColor(0, 0, 0, 0).rgba();
  for (int row = 0; row < rows; row++) {
    for (int col = 0; col < cols; col++) {
      QRgb c = color_img.pixel(col, row);
      if (qAlpha(c) == 0) { // nodata in the DEM
        out.setPixel(col, row, transparent);
        continue;
      }
      double s = 1.0;
      if (same_size) {
        QRgb sh = shade_img.pixel(col, row);
        if (qAlpha(sh) == 0) { // nodata in the hillshade
          out.setPixel(col, row, transparent);
          continue;
        }
        s = qGray(sh) / 255.0;
      }
      out.setPixel(col, row, qRgba(int(qRed(c)*s), int(qGreen(c)*s),
                                   int(qBlue(c)*s), qAlpha(c)));
    }
  }
  return out;
}

// Draw the images on the screen
void MainWidget::drawImage(QPainter* paint) {

  // Sometimes we arrive here prematurely, before the window geometry was
  // determined. Then, there is nothing to do.

  if (m_current_view.empty()) return;

  // See where it fits on the screen
  BBox2i full_screen_box;
  full_screen_box.grow(floor(world2screen(m_current_view.min())));
  full_screen_box.grow(ceil(world2screen(m_current_view.max())));

  // Keep track of which pixels were drawn. Initialize with zeros.
  ImageView<int> drawn_already;
  if (app_data.use_georef) {
    drawn_already.set_size(full_screen_box.max().x(), full_screen_box.max().y());
    for (int col = 0; col < drawn_already.cols(); col++) {
      for (int row = 0; row < drawn_already.rows(); row++) {
        drawn_already(col, row) = 0;
      }
    }
  }

  // Stopwatch sw1;
  // sw1.start();

  // When using georeferenced images we will draw the last image to be drawn
  // first, so that we skip the pixels from other images that are covered by it.
  // This is a speedup. Needs to be implemented also without a georef and when
  // there exist csv files (which will be tricky).
  std::vector<int> draw_order;
  bool has_csv = false;
  for (int j = m_beg_image_id; j < m_end_image_id; j++) {
    int i = m_filesOrder[j]; // image index

    // Don't show files the user wants hidden
    if (m_chooseFiles && m_chooseFiles->isHidden(app_data.images[i].name))
      continue;

    draw_order.push_back(i);
    
    if (app_data.images[i].m_isCsv)
      has_csv = true;
  }
  // If any image is semi-transparent, draw bottom-to-top and do not skip
  // already-drawn pixels, so the layers blend. Otherwise keep the speedup of
  // drawing the top image first and skipping what it covers.
  bool any_transparent = false;
  for (int i = m_beg_image_id; i < m_end_image_id; i++)
    any_transparent = any_transparent || (app_data.images[i].opacity < 1.0);

  if (app_data.use_georef && !has_csv && !any_transparent)
    std::reverse(draw_order.begin(), draw_order.end());

  // For --colorize, compute joint min/max across all images in this widget
  vw::Vector2 joint_bounds(std::numeric_limits<double>::max(),
                           -std::numeric_limits<double>::max());
  bool any_colorize = false;
  for (int i = m_beg_image_id; i < m_end_image_id; i++)
    any_colorize = any_colorize || app_data.images[i].colorize;
  if (any_colorize)
    joint_bounds = calcJointBounds(app_data.images,
                                   m_beg_image_id, m_end_image_id);

  // Draw the images
  // TODO(oalexan1): Must use a single QImage, that will be updated as we go
  // over images and scattered points in csv.
  for (size_t j = 0; j < draw_order.size(); j++) {

    int i = draw_order[j]; // image index

    // Load if not loaded so far
    app_data.images[i].load();

    if (app_data.images[i].m_isPoly)
      continue; // those will be always drawn on top of images, to be done later

    // TODO(oalexan1): Must draw this onto a QImage and then draw the QImage
    // Onto the same QImage will draw the imgaes.
    //QImage image;
    //QPainter local_painter(&image); 
    // later pass this to the widget painter.
    // Maybe should replace m_pixmap with QImage.
    if (app_data.images[i].m_isCsv) {
      MainWidget::drawScatteredData(paint, i, joint_bounds);
      continue; // there is no image, so no point going on
    }

    // The portion of the image in the current view.
    BBox2 curr_world_box = m_current_view;
    curr_world_box.crop(app_data.worldBox(i));

    // This is a bugfix for the case when the world boxes
    // of images do not overlap.
    if (curr_world_box.empty())
      continue;

    // See where it fits on the screen
    BBox2i screen_box;
    screen_box.grow(floor(world2screen(curr_world_box.min())));
    screen_box.grow(ceil(world2screen(curr_world_box.max())));

    // Ensure the screen box is never empty
    if (screen_box.min().x() >= screen_box.max().x())
      screen_box.max().x() = screen_box.min().x() + 1;
    if (screen_box.min().y() >= screen_box.max().y())
      screen_box.max().y() = screen_box.min().y() + 1;

    // If all screen pixels are drawn already based on images that should be
    // on top of this one, no need to draw this image. Skip this optimization
    // when blending, as then a covered image must still be drawn to show through.
    if (app_data.use_georef && !any_transparent) {
      bool all_drawn = true;
      #pragma omp parallel for
      for (int x = screen_box.min().x(); x < screen_box.max().x(); x++) {
        for (int y = screen_box.min().y(); y < screen_box.max().y(); y++) {
          if (drawn_already(x, y) == 0) {
            #pragma omp critical
            all_drawn = false;
            break;
          }
        }
      }
      if (all_drawn)
       continue; // cannot break as the next image may use a different screen box
    }

    // Go from world coordinates to pixels in the current image.
    BBox2 image_box = app_data.world2image_trans(curr_world_box, i);

    // Indices of the pixels whose area [i - 0.5, i + 0.5] meets this box
    image_box.min() = floor(image_box.min() + Vector2(0.5, 0.5));
    image_box.max() = ceil(image_box.max() + Vector2(0.5, 0.5));

    // Since the image portion contained in image_box could be huge, but the
    // screen area small, render a sub-sampled version of the image for speed.
    // Increase the scale a little. This will make the image a little blurrier
    // but will be faster to render.
    double scale = sqrt((1.0*image_box.width()) * image_box.height())/
      std::max(1.0, sqrt((1.0*screen_box.width()) * screen_box.height()));
    scale *= 1.3;
    
    double scale_out = 1.0; // will be modified by get_image_clip()
    BBox2i region_out;
    bool highlight_nodata = (app_data.images[i].m_display_mode == THRESHOLDED_VIEW);
    if (!std::isnan(asp::stereo_settings().nodata_value)) {
      // When the user specifies --nodata-value, we will show
      // nodata pixels as transparent.
      highlight_nodata = false;
    }

    // Build a colormap if this image has colorize set
    vw::Colormap const* colormap_ptr = nullptr;
    vw::Colormap colormap_obj = buildColormap("binary-red-blue");
    if (app_data.images[i].colorize && !app_data.images[i].colormap.empty()) {
      colormap_obj = buildColormap(app_data.images[i].colormap);
      colormap_ptr = &colormap_obj;
    }

    QImage qimg;
    if (app_data.images[i].m_display_mode == HILLSHADE_COLORIZED_VIEW) {
      // Colorize the DEM on the fly (so it responds to --min/--max), then
      // multiply by the hillshade gray read from its pyramid. The hillshade was
      // generated by maybeGenHillshade() into the HILLSHADED_VIEW variant.
      vw::Colormap cmap = buildColormap(app_data.images[i].colormap.empty() ?
                                        "binary-red-blue" :
                                        app_data.images[i].colormap);
      QImage color_img, shade_img;
      double shade_scale_out = 1.0;
      vw::BBox2i shade_region_out;
      app_data.images[i].img().get_image_clip(scale, image_box,
                                              false, &cmap, joint_bounds,
                                              color_img, scale_out, region_out);
      app_data.images[i].m_variants[HILLSHADED_VIEW].image.get_image_clip
        (scale, image_box, false, NULL, vw::Vector2(),
         shade_img, shade_scale_out, shade_region_out);
      qimg = colorHillshade(color_img, shade_img);
    } else {
      app_data.images[i].currentImg().get_image_clip(scale, image_box,
                                                     highlight_nodata,
                                                     colormap_ptr,
                                                     joint_bounds,
                                                     qimg, scale_out,
                                                     region_out);
    }

    // Draw on image screen
    Stopwatch sw4;
    sw4.start();

    // Per-image opacity, for overlaid images (georef or single-window). Applies
    // to both draw paths below. Reset to opaque afterwards.
    paint->setOpacity(app_data.images[i].opacity);

    if (!app_data.use_georef) {
      // No georeference. Place the clip at the exact area of its pixels. Pixel
      // k at this level covers full-res pixels from k*scale_out, each pixel
      // centered at its integer index. The last one may be partial.
      Vector2 a = scale_out * Vector2(region_out.min());
      Vector2 b = scale_out * Vector2(region_out.max());
      b.x() = std::min(b.x(), app_data.images[i].image_bbox.max().x());
      b.y() = std::min(b.y(), app_data.images[i].image_bbox.max().y());
      BBox2 clip_area(a - Vector2(0.5, 0.5), b - Vector2(0.5, 0.5));
      BBox2 S = world2screen(app_data.image2world_trans(clip_area, i));
      QRectF rect(S.min().x(), S.min().y(), S.width(), S.height());
      paint->drawImage(rect, qimg);
    } else {
      MainWidget::renderGeoreferencedImage(scale_out, i, paint, has_csv, qimg,
                                           screen_box, region_out, drawn_already,
                                           !any_transparent);
    }

    paint->setOpacity(1.0);

  } // End loop through input images

  // sw1.stop();
  // vw_out() << "Render time (seconds): " << sw1.elapsed_seconds() << "\n";

  return;
} // End function drawImage()

// Draw irregular xyz data to be plotted at (x, y) location with z giving
// the intensity. May be colorized.
// TODO(oalexan1): There is a bug now. Need to record the screen pixels
// at which drawScatteredData() was called, and then not draw over them.
// See the caller of this function.
// It sounds like your problem would be best solved by rendering the widget to a
// pixmap (within the paint event), and then drawing that pixmap to the screen
// in the paint event. This way, you can draw the scattered data to the pixmap,
// and it will be preserved across paint events.
// https://stackoverflow.com/questions/13058669/how-to-obtain-the-frame-buffer-from-within-qwidgets-paintevent
void MainWidget::drawScatteredData(QPainter* paint, int image_index,
                                   vw::Vector2 const& bounds_override) {

  int r = asp::stereo_settings().plot_point_radius;

  // Use caller-provided joint bounds when valid, otherwise compute locally
  double min_val = 0.0, max_val = 0.0; // will change
  if (bounds_override[0] < bounds_override[1]) {
    min_val = bounds_override[0];
    max_val = bounds_override[1];
  } else if (asp::stereo_settings().min < asp::stereo_settings().max) {
    min_val = asp::stereo_settings().min;
    max_val = asp::stereo_settings().max;
  } else {
    findRobustBounds(app_data.images[image_index].scattered_data,
                     min_val, max_val);
  }

  vw::Colormap colormap = buildColormap(app_data.images[image_index].colormap);

  for (size_t pt_it = 0; pt_it < app_data.images[image_index].scattered_data.size(); pt_it++) {
    auto const& P = app_data.images[image_index].scattered_data[pt_it];

    vw::Vector2 world_P = app_data.proj2world(subvector(P, 0, 2), image_index);
    Vector2 screen_P = world2screen(world_P);
    QPoint Q(screen_P.x(), screen_P.y());

    // Scale the intensity to [0, 1]
    double s = (P[2] - min_val) / (max_val - min_val);
    if (max_val <= min_val)
      s = 0.0; // degenerate case
    if (s > 1.0)
      s = 1.0;
    if (s < 0.0)
      s = 0.0;

    QColor c;
    if (app_data.images[image_index].colorize) {
      // Get the color from the colormap
      PixelRGB<uint8> v = colormap(s).child();
      c = QColor(v[0], v[1], v[2]);
    } else {
      // Grayscale color
      s = round(255.0 * s);
      c = QColor(s, s, s);
    }

    // Draw the ball
    paint->setPen(QPen(c));
    paint->setBrush(QBrush(c));
    paint->drawEllipse(Q, r, r);
  }

  return;
}

void MainWidget::updateCurrentMousePosition() {
  m_curr_world_pos = screen2world(m_curr_pixel_pos);
}

vw::BBox2 MainWidget::current_view() const {
  return m_current_view;
}

void MainWidget::zoomToRegion(vw::BBox2 const& region) {
  if (region.empty()) {
    popUp("Cannot zoom to empty region.");
    return;
  }
  double ratio = double(m_window_width) / double(m_window_height);
  m_current_view = vw::expandBoxToRatio(region, ratio);
  refreshPixmap();
}

// --------------------------------------------------------------
//             MainWidget Event Handlers
// --------------------------------------------------------------

void MainWidget::refreshPixmap() {
  // This is an expensive function. It will completely redraw
  // what is on the screen. For that reason, don't draw directly on
  // the screen, but rather into m_pixmap, which we use as a cache.
  // If just tiny redrawings are necessary, such as updating the
  // rubberband, simply pull the view from this cache,
  // and update the rubberband on top of it. This technique
  // is a well-known design pattern in Qt.
  if (asp::stereo_settings().zoom_all_to_same_region && m_can_emit_zoom_all_signal) {
    m_can_emit_zoom_all_signal = false;
    emit zoomAllToSameRegionSignal(m_beg_image_id);
    // Now we call the parent, which will set the zoom window,
    // and call back here for all widgets.
    return;
  }

  m_pixmap = QPixmap(size());
  m_pixmap.fill(m_backgroundColor);
  QPainter paint;
  paint.begin(&m_pixmap);
  MainWidget::drawImage(&paint);
  paint.end();  // Make sure to end the painting session

  // Invokes MainWidget::PaintEvent(). This will draw the pixmap on the screen,
  // and draw the rubberband, interest points, etc. on top of it.
  update();
  return;
}

void MainWidget::paintEvent(QPaintEvent * /* event */) {

  if (m_firstPaintEvent) {
    // This will be called the very first time the display is
    // initialized. We will paint into the pixmap, and
    // then display the pixmap on the screen.
    m_firstPaintEvent = false;
    refreshPixmap();
  }

  // Note that we draw from the cached pixmap, instead of redrawing
  // the image from scratch.
  QPainter paint(this);
  paint.drawPixmap(0, 0, m_pixmap);

  QColor      rubberBandColor = QColor("yellow");
  QColor      cropWinColor    = QColor("red");
  std::string polyColorStr    = m_polyColor;
  QColor      polyColor       = QColor(polyColorStr.c_str());

  // We will color the rubberband in the crop win color if we are
  // in crop win mode.
  if (m_cropWinMode)
    paint.setPen(cropWinColor);
  else
    paint.setPen(rubberBandColor);

  // Draw the rubberband. We adjust by subtracting 1 from right and
  // bottom corner below to be consistent with updateRubberBand(), as
  // rect.bottom() is rect.top() + rect.height()-1.
  paint.drawRect(m_rubberBand.normalized().adjusted(0, 0, -1, -1));

  // Draw the stereo crop window.  Note that the stereo crop window
  // may exist independently of whether the rubber band exists.
  if (!m_stereoCropWin.empty()) {
    // TODO(oalexan1): Is this logic redundant given the block below?
    QRect R = bbox2qrect(world2screen(m_stereoCropWin));
    paint.setPen(cropWinColor);
    paint.drawRect(R.normalized().adjusted(0, 0, -1, -1));
  }

  // If we allow multiple selection windows
  for (size_t win = 0; win < m_selectionRectangles.size(); win++) {
    QRect R = bbox2qrect(world2screen(m_selectionRectangles[win]));
    paint.setPen(cropWinColor);
    paint.drawRect(R.normalized().adjusted(0, 0, -1, -1));

    // Bugfix for when the selection rectangle is too small to be seen
    // by the user.  We draw a small circle.
    if (R.width() < 2 && R.height() < 2) {
      paint.setPen(cropWinColor);
      paint.setBrush(cropWinColor);
      // Find Qrect upper-left-corner
      int x0 = R.x() + R.width()/2;
      int y0 = R.y() + R.height()/2;
      int len = 2;
      paint.drawEllipse(x0, y0, 2*len, 2*len);
    }
  }

  // TODO(oalexan1): All the logic below must be in its own function,
  // called for example plotPolygons().
  // When deleting vertices need to use a georef as well.

  bool plotPoints    = false, plotEdges = true, plotFilled = false;
  int  drawVertIndex = 0;
  bool isPolyClosed  = false;
  std::string layer  = "";

  // Plot the polygonal line which we are profiling
  if (m_profile.mode) {
    vw::dPoly poly;
    poly.appendPolygon(m_profile.x.size(),
                        vw::vecPtr(m_profile.x),
                        vw::vecPtr(m_profile.y),
                        isPolyClosed, polyColorStr, layer);
    bool showIndices = false;
    MainWidget::plotPoly(plotPoints, plotEdges, plotFilled, showIndices,
                          m_lineWidth, drawVertIndex, polyColor, paint,
                          poly);
  }

  // TODO(oalexan1): Should the persistent polygons be drawn
  // as part of the drawImage() call? That will be a lot more efficient
  // than being redrawn any time the mouse moves, etc. But then how to handle
  // polygons being edited?
  
  MainWidget::plotPolys(paint);
  
  // Call another function to handle drawing the interest points
  // This drawing is expensive as it happens every time paintEvent()
  // is called, which is is countless times when the mouse is
  // dragged, for example.  But such a high refresh rate may be
  // necessary for editing interest point matches and polygons.
  // Something clever is needed, such as putting polygons and interest
  // points which are not modified in refreshPixmap() which is called rarely,
  // and here putting only the actively modified elements. For now,
  // editing of ip is not allowed for viewing pairwise matches, so those
  // ip are drawn in refreshPixmap()
  if (asp::stereo_settings().view_matches ||
      asp::stereo_settings().pairwise_matches ||
      asp::stereo_settings().pairwise_clean_matches) {
    if (m_end_image_id - m_beg_image_id > 1) {
      asp::stereo_settings().view_matches = false;
      popUp("Images must be side-by-side to view/edit matches.");
      emit toggleViewMatchesSignal();
    } else {
      m_match_mgr.drawInterestPoints(&paint, this, m_beg_image_id, m_base_image_id, 
                                     m_window_width, m_window_height);
    }
  }

} // end paint event

// Call paintEvent() on the edges of the rubberband.
// Use a margin wider than 1 pixel to account for HiDPI/Retina displays
// where devicePixelRatio > 1.
void MainWidget::updateRubberBand(QRect & R) {
  QRect rect = R.normalized();
  if (rect.width() > 0 || rect.height() > 0) {
    int w = devicePixelRatio() + 1;
    update(rect.left() - w, rect.top() - w, rect.width() + 2*w, w*2);
    update(rect.left() - w, rect.top() - w, w*2, rect.height() + 2*w);
    update(rect.left() - w, rect.bottom() - w, rect.width() + 2*w, w*2);
    update(rect.right() - w, rect.top() - w, w*2, rect.height() + 2*w);
  }
}

// Convert a length in pixels to a length in world coordinates
double MainWidget::pixelToWorldDist(double pd) {

  Vector2 p = screen2world(Vector2(0, 0));
  Vector2 q = screen2world(Vector2(pd, 0));

  return norm_2(p-q);
}

void MainWidget::viewMatches() {
  // Complain if there are multiple images and matches was turned on
  if ((m_end_image_id - m_beg_image_id != 1) && asp::stereo_settings().view_matches) {
    asp::stereo_settings().view_matches = false;
    popUp("Must have the images side-by-side to view/edit interest point matches.");
    emit toggleViewMatchesSignal();
    return;
  }
  
  update(); // redraw matches on top of existing images
}

void MainWidget::addMatchPoint() {

  if (m_beg_image_id >= static_cast<int>(m_match_mgr.m_matchlist.getNumImages())) {
    popUp("Number of existing matches is corrupted. Cannot add matches.");
    return;
  }

  if (m_end_image_id - m_beg_image_id != 1) {
    asp::stereo_settings().view_matches = false;
    popUp("Must have the images side-by-side to view/edit interest point matches.");
    emit toggleViewMatchesSignal();
    return;
  }

  if (!asp::stereo_settings().view_matches) {
    popUp("Must turn on viewing matches from the menu to add interest point matches.");
    emit toggleViewMatchesSignal();
    return;
  }
  
  m_match_mgr.m_editingMatches = true;

  // Convert mouse coords to world coords then image coords.
  Vector2 world_coord    = screen2world(Vector2(m_mousePrsX, m_mousePrsY));
  Vector2 P              = app_data.world2image_trans(world_coord, m_base_image_id);

  // Try to add the new IP.
  bool is_good = m_match_mgr.m_matchlist.addPoint(m_beg_image_id, vw::InterestPoint(P.x(), P.y()));

  if (!is_good) {
    popUp(std::string("Add matches by adding a point in the left-most ")
          + "image and corresponding matches in the other images left to right. "
          + "Cannot add this match.");
    return;
  }

  // Must refresh the matches in all the images, not just this one.
  // Will keep the zoom level.
  emit updateMatchesSignal();
}

// We cannot delete match points unless all images have the same number of them.
void MainWidget::deleteMatchPoint() {

  if (m_end_image_id - m_beg_image_id != 1) {
    popUp("Must have just one image in each window to delete interest point matches.");
    return;
  }

  if (!asp::stereo_settings().view_matches) {
    popUp("Must turn on viewing matches from the menu to delete interest point matches.");
    emit toggleViewMatchesSignal();
    return;
  }

  if (m_match_mgr.m_matchlist.getNumPoints() == 0) {
    popUp("No matches to delete.");
    return;
  }

  // Find the closest match to this point.
  Vector2 P = screen2world(Vector2(m_mousePrsX, m_mousePrsY));
  P = app_data.world2image_trans(P, m_base_image_id);
  double dist_limit = MATCH_POINT_DISTANCE_LIMIT;
  int min_index = m_match_mgr.m_matchlist.findNearestMatchPoint(m_beg_image_id, P, dist_limit);

  if (min_index < 0) {
    popUp("Did not find a nearby match to delete.");
    return;
  }

  m_match_mgr.m_editingMatches = true;
  bool result = false;
  try {
    result = m_match_mgr.m_matchlist.deletePointAcrossImages(min_index);
  } catch (std::exception const& e) {
    popUp(e.what());
    return;
  }

  if (result) {
    // Must refresh the matches in all the images, not just this one
    if (asp::stereo_settings().view_matches) {
      // Will keep the zoom level
      emit updateMatchesSignal();
    } else {
      // Will reset the layout before continuing with matches
      asp::stereo_settings().view_matches = true;
      emit toggleViewMatchesSignal();
    }
  }
}

// Delete the selections that contain the current point
void MainWidget::deleteSelection() {

  Vector2 P = screen2world(Vector2(m_mousePrsX, m_mousePrsY));

  // The main crop win
  if (m_stereoCropWin.contains(P)) {
    QRect R = bbox2qrect(world2screen(m_stereoCropWin));
    updateRubberBand(R); // mark that later we should redraw this polygonal line
    m_stereoCropWin = BBox2();
  }

  std::vector<BBox2> curr_rects;
  for (size_t it = 0; it < m_selectionRectangles.size(); it++) {
    if (!m_selectionRectangles[it].contains(P)) {
      curr_rects.push_back(m_selectionRectangles[it]);
    } else {
      QRect R = bbox2qrect(world2screen(m_selectionRectangles[it]));
      updateRubberBand(R); // mark that later we should redraw this polygonal line
    }
  }
  m_selectionRectangles = curr_rects;

  return;
}

// Hide images not intersecting given selected region
void MainWidget::hideImagesNotInRegion() {

  if (!m_chooseFiles)
    return;

  if (m_stereoCropWin.empty()) {
    popUp("Must select a region with Control-Mouse before invoking this.");
    return;
  }

  for (int j = m_beg_image_id; j < m_end_image_id; j++) {

    int image_it = m_filesOrder[j];
    std::string fileName = app_data.images[image_it].name;
    BBox2i image_box
      = pixelsInBox(app_data.world2image_trans(m_stereoCropWin, image_it));
    image_box.crop(BBox2i(0, 0, app_data.images[image_it].img().cols(),
                          app_data.images[image_it].img().rows()));

    if (image_box.empty())
      m_chooseFiles->hide(fileName);
    else
    m_chooseFiles->unhide(fileName);
  }

  refreshPixmap();

  return;
}

// Show the current image threshold, and allow the user to change it.
void MainWidget::setThreshold() {

  std::ostringstream oss;
  oss.precision(17);
  oss << m_threshold.value;
  std::string imageThresh = oss.str();
  bool ans = getStringFromGui(this,
      "Image threshold",
      "Image threshold",
      imageThresh,
      imageThresh);
  if (!ans)
    return;

  double thresh = atof(imageThresh.c_str());
  MainWidget::setThreshold(thresh);
}

void MainWidget::setThreshold(double thresh) {

  int non_poly_image = 0;
  int num_non_poly_images = 0;
  for (int image_iter = m_beg_image_id; image_iter < m_end_image_id; image_iter++) {
    if (!app_data.images[image_iter].m_isPoly && !app_data.images[image_iter].m_isCsv)
      num_non_poly_images++;
    non_poly_image = image_iter;
  }

  if (num_non_poly_images > 1) {
    if (std::isnan(asp::stereo_settings().nodata_value))
      popUp("Must have just one image in each window to set the image threshold.");
    else
      popUp("Must have just one image in each window to use the nodata value option.");
    return;
  }

  m_threshold.value = thresh;
  vw_out() << "Image threshold for " << app_data.images[non_poly_image].name
      << ": " << m_threshold.value << std::endl;
}

// TODO(oalexan1): Each image must know its threshold
double MainWidget::getThreshold() const {
  return m_threshold.value;
}

// Set the azimuth and elevation for hillshaded images
void MainWidget::setHillshadeParams() {

  std::ostringstream oss;
  oss.precision(17);
  oss << m_hillshade.azimuth
      << " "
      << m_hillshade.elevation << std::endl;

  std::string azimuthElevation = oss.str();
  bool ans = getStringFromGui(this,
      "Hillshade azimuth and elevation",
      "Hillshade azimuth and elevation",
      azimuthElevation,
      azimuthElevation);
  if (!ans)
    return;

  std::istringstream iss(azimuthElevation);
  double a, e;
  if (! (iss >> a >> e)) {
    popUp("Could not read the hillshade azimuth and elevation values.");
    return;
  }
  m_hillshade.azimuth = a;
  m_hillshade.elevation = e;

  MainWidget::maybeGenHillshade();
  refreshPixmap();

  vw_out() << "Hillshade azimuth and elevation for " << app_data.images[m_beg_image_id].name
           << ": " << m_hillshade.azimuth << ' ' << m_hillshade.elevation << "\n";
}

// Set the colormap style for the images in this widget (from the right-click
// menu). It takes effect in the colorized and colorized-hillshade views. Can be
// a named style (:numref:`colormap`) or the path to a colormap file.
void MainWidget::setColormap() {

  std::string colormap = app_data.images[m_beg_image_id].colormap;
  bool ans = getStringFromGui(this, "Colormap style", "Colormap style",
                              colormap, colormap);
  if (!ans || colormap.empty())
    return;

  for (int i = m_beg_image_id; i < m_end_image_id; i++) {
    if (app_data.images[i].isPolyOrCsv())
      continue;
    app_data.images[i].colormap = colormap;
  }

  refreshPixmap();       // the colormap is applied on the fly when drawing
  emit setColormapSignal(); // refresh the colorbar too
}

// Set the drawing opacity for the images in this widget (from the right-click
// menu). Only visible for overlaid images (georeferenced or single-window). A
// value of 1 is opaque, 0 is fully transparent.
void MainWidget::setOpacity() {

  std::ostringstream oss;
  oss << app_data.images[m_beg_image_id].opacity;
  std::string opacity = oss.str();
  bool ans = getStringFromGui(this, "Image opacity (0 to 1)",
                              "Image opacity (0 to 1)", opacity, opacity);
  if (!ans)
    return;

  double val = atof(opacity.c_str());
  val = std::max(0.0, std::min(1.0, val));

  for (int i = m_beg_image_id; i < m_end_image_id; i++) {
    if (app_data.images[i].isPolyOrCsv())
      continue;
    app_data.images[i].opacity = val;
  }

  refreshPixmap(); // the opacity is applied on the fly when drawing
}

// Save the current view to a file
void MainWidget::saveScreenshot() {

  QString fileName =
    QFileDialog::getSaveFileName(this, tr("Save screenshot"),
                                    "./screenshot.png", tr("(*.png *.bmp *.xpm)"));
  if (fileName.toStdString() == "")
    return;

  QImageWriter writer(fileName);
  if (!writer.write(m_pixmap.toImage())) {
    popUp(writer.errorString().toStdString());
  }

}

// The input is a box of pixels, such as from --left-image-crop-win
void MainWidget::setCropWin(vw::BBox2 const& stereoCropWin) {
  vw::BBox2i P(round(stereoCropWin.min().x()), round(stereoCropWin.min().y()),
               round(stereoCropWin.width()), round(stereoCropWin.height()));
  m_stereoCropWin = app_data.image2world_trans(pixelArea(P), m_beg_image_id);
}

} // namespace asp
