#include "bilsequenceactions.h"

#include <steviapp/datablocks/project.h>
#include <steviapp/datablocks/datatable.h>
#include <steviapp/datablocks/image.h>
#include <steviapp/datablocks/trajectory.h>
#include <steviapp/datablocks/mounting.h>
#include <steviapp/datablocks/cameras/pushbroompinholecamera.h>
#include <steviapp/control/application.h>
#include <steviapp/control/mainwindow.h>
#include <steviapp/control/trajectoryactions.h>
#include <steviapp/gui/stepprocessmonitorbox.h>
#include <steviapp/gui/imageviewer.h>
#include <steviapp/gui/imageadapters/imagedatadisplayadapter.h>
#include <steviapp/gui/cornermatchingeditor.h>

#include <steviapp/datablocks/project.h>
#include <steviapp/datablocks/landmark.h>
#include <steviapp/datablocks/trajectory.h>

#include <steviapp/vision/indexed_timed_sequence.h>
#include <steviapp/vision/type_conversions.h>
#include <steviapp/vision/sparseMatchingPipeline.h>

#include <steviapp/sparsesolver/sbagraphreductor.h>
#include <steviapp/sparsesolver/modularsbasolver.h>
#include <steviapp/sparsesolver/sbamodules/trajectorybasesbamodule.h>
#include <steviapp/sparsesolver/sbamodules/landmarkssbamodule.h>
#include <steviapp/sparsesolver/sbamodules/imagealignementsbamodule.h>
#include <steviapp/sparsesolver/sbamodules/correspondencessetsbamodule.h>
#include <steviapp/sparsesolver/sbamodules/localcoordinatesystemsbamodule.h>
#include <steviapp/sparsesolver/sbamodules/pinholecameraprojectormodule.h>

#include "steviapp/sparsesolver/costfunctors/modularuvprojection.h"
#include "steviapp/sparsesolver/costfunctors/posedecoratorfunctors.h"

#include "steviapp/control/cornerdetectionactions.h"
#include "steviapp/control/imagebaseactions.h"

#include <StereoVision/geometry/core.h>
#include <StereoVision/geometry/rotations.h>
#include <StereoVision/geometry/sensorframesconvention.h>
#include <StereoVision/io/image_io.h>
#include <StereoVision/interpolation/interpolation.h>
#include <StereoVision/imageProcessing/colorConversions.h>

#include "../datablocks/bilacquisitiondata.h"
#include "../datablocks/inputdtm.h"

#include "../gui/trajectoryvieweditor.h"
#include "../gui/bilcubevieweditor.h"
#include "../gui/prerectifiedbillvieweditor.h"
#include "../gui/exportorthophotooptionsdialog.h"
#include "../gui/pushbroomoptimizationconfigdialog.h"
#include "../gui/simulatepushbroomtiepointsoptiondialog.h"

#include "../processing/rectifybilseqtoorthosteppedprocess.h"

#include "../solving/bilsequencesbamodule.h"
#include "../solving/dtmtiepointsmodule.h"

#include "io/read_envi_bil.h"

#include "io/georasterreader.h"

#include "processing/texturegeneration.h"
#include "processing/pushbroomprojections.h"
#include "processing/relativeoffsetsestimator.h"

#include "bilsequenceactionmanager.h"

#include <QList>
#include <QDir>
#include <QThread>

#include <QFileDialog>
#include <QMessageBox>
#include <QInputDialog>
#include <QFileInfo>
#include <QDesktopServices>
#include <QDialog>
#include <QHBoxLayout>
#include <QGroupBox>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QDialogButtonBox>

#include <algorithm>
#include <random>

#include <proj.h>

namespace PikaLTools {

int loadBilSequenceFromFolder(StereoVisionApp::Project* p, QString const& pFolder) {

    QString folder = pFolder;

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    if (mw != nullptr and folder.isEmpty()) {
        if (mw->isVisible()) {
            //in case we have a gui
            folder = QFileDialog::getExistingDirectory(mw, QObject::tr("Get bil sequence dir"));

            if (folder.isEmpty()) {
                return 1;
            }
        }
    }

    QList<QString> bilFiles;

    QDir mainFolder(folder);

    //List the folders within the main folder
    QStringList subFolders = mainFolder.entryList();
    std::sort(subFolders.begin(), subFolders.end(), [] (QString str1, QString str2) {
        QString n1 = str1.split("-").last();
        QString n2 = str2.split("-").last();

        bool ok;
        int i1 = n1.toInt(&ok);

        if (!ok) {
            return false;
        }

        int i2 = n2.toInt(&ok);

        if (!ok) {
            return true;
        }

        return i1 < i2;
    });

    for (QString subFolder : subFolders) {

        if (subFolder == "." or subFolder == "..") {
            continue;
        }

        QString fullPath = mainFolder.absoluteFilePath(subFolder);

        QFileInfo dirInfos(fullPath);

        if (!dirInfos.isDir()) {
            continue;
        }

        QDir subDir(fullPath);

        QStringList entries = subDir.entryList({"*.bil"});

        if (entries.size() == 1) {
            bilFiles.push_back(subDir.absoluteFilePath(entries[0]));
        }
    }

    //create a bilsequence with the list
    qint64 id = p->createDataBlock(BilSequenceAcquisitionData::staticMetaObject.className());

    if (id < 0) {
        return 1;
    }

    BilSequenceAcquisitionData* sequence = p->getDataBlock<BilSequenceAcquisitionData>(id);

    if (sequence == nullptr) {
        return 1;
    }

    sequence->setBilSequence(bilFiles);

    return 0;

}


bool showLcfTrajectory(BilSequenceAcquisitionData* bilSequence) {

    if (bilSequence == nullptr) {
        return false;
    }

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    if (mw == nullptr) {
        return false; //need main windows to display trajectory
    }

    StereoVisionApp::Editor* e = mw->openEditor(TrajectoryViewEditor::staticMetaObject.className());

    TrajectoryViewEditor* trjve = qobject_cast<TrajectoryViewEditor*>(e);

    if (trjve == nullptr) {
        return false;
    }

    trjve->setTrajectory(*bilSequence);

    QObject::connect(bilSequence, &BilSequenceAcquisitionData::bilSequenceChanged, trjve, [trjve, bilSequence] () {
        trjve->setTrajectory(*bilSequence);
    }); //TODO: ensure this connection can be destroyed later

    return true;
}

bool showBilImage(BilSequenceAcquisitionData *bilSequence) {

    if (bilSequence == nullptr) {
        return false;
    }

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    if (mw == nullptr) {
        return false; //need main windows to display trajectory
    }

    StereoVisionApp::Editor* e = mw->openEditor(BilCubeViewEditor::staticMetaObject.className(),
                                                QString("%1").arg(bilSequence->internalId()));

    BilCubeViewEditor* bcve = qobject_cast<BilCubeViewEditor*>(e);

    if (bcve == nullptr) {
        return false;
    }

    bcve->setSequence(bilSequence);

    return true;

}



bool exportBilLandmarks(BilSequenceAcquisitionData *bilSequence,  QString const& pOutFile) {


    QString outFile = pOutFile;

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    if (mw != nullptr and outFile.isEmpty()) {
        if (mw->isVisible()) {
            //in case we have a gui
            outFile = QFileDialog::getSaveFileName(mw, QObject::tr("Export landmarks to"), QString(), QObject::tr("csv Files (*.csv)"));

            if (outFile.isEmpty()) {
                return false;
            }
        }
    }

    QVector<BilSequenceLandmark*> landmarks;

    for (qint64 id : bilSequence->listTypedSubDataBlocks(BilSequenceLandmark::staticMetaObject.className())) {
        BilSequenceLandmark* lm = bilSequence->getBilSequenceLandmark(id);

        if (lm == nullptr) {
            continue;
        }

        landmarks.push_back(lm);
    }

    QFile fout(outFile);

    if (!fout.open(QFile::WriteOnly)) {
        return false;
    }

    QTextStream out(&fout);

    out << "Landmark name" << "," << "X coord" << "," << "Y coord" << Qt::endl;

    for (BilSequenceLandmark* lm : landmarks) {
        StereoVisionApp::Landmark* alm = lm->attachedLandmark();

        if (alm == nullptr) {
            continue;
        }

        out << alm->objectName() << "," << lm->x().value() << "," << lm->y().value() << Qt::endl;
    }

    fout.close();
    return true;
}


bool exportBilRectifiedLandmarks(BilSequenceAcquisitionData *bilSequence, bool optimized, QString const& pOutFile) {

    if (bilSequence == nullptr) {
        return false;
    }

    QString outFile = pOutFile;

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    if (mw != nullptr and outFile.isEmpty()) {
        if (mw->isVisible()) {
            //in case we have a gui
            outFile = QFileDialog::getSaveFileName(mw, QObject::tr("Export landmarks to"), QString(), QObject::tr("csv Files (*.csv)"));

            if (outFile.isEmpty()) {
                return false;
            }
        }
    }

    QVector<BilSequenceLandmark*> landmarks;

    for (qint64 id : bilSequence->listTypedSubDataBlocks(BilSequenceLandmark::staticMetaObject.className())) {
        BilSequenceLandmark* lm = bilSequence->getBilSequenceLandmark(id);

        if (lm == nullptr) {
            continue;
        }

        landmarks.push_back(lm);
    }

    StereoVisionApp::PushBroomPinholeCamera* cam = bilSequence->getAssignedCamera();

    if (cam == nullptr) {
        return false;
    }

    double fLen = cam->fLen().value();

    if (optimized) {
        fLen = cam->optimizedFLen().valueOr(fLen);
    }

    QFile fout(outFile);

    if (!fout.open(QFile::WriteOnly)) {
        return false;
    }

    QTextStream out(&fout);

    out << "#rectified landmark positions are equivalent to a pinhole camera without distortion" << "\n";
    out << "#Camera focal lenght = " << fLen << " Principal point = (0,0)" << "\n";
    out << "Landmark name" << "," << "Time (y coord)" << "," << "U coord" << "," << "V coord" << "\n";

    for (BilSequenceLandmark* lm : landmarks) {

        double time = bilSequence->getTimeFromPixCoord(lm->y().value());
        std::array<double,3> direction = cam->getSensorViewDirection(lm->x().value(), optimized);

        double u = direction[0]/direction[2] * fLen;
        double v = direction[1]/direction[2] * fLen;

        StereoVisionApp::Landmark* alm = lm->attachedLandmark();

        if (alm == nullptr) {
            continue;
        }

        out << alm->objectName() << "," << QString("%1").arg(time, 0, 'f', 4) << "," << u << "," << v << "\n";
    }

    fout.close();
    return true;
}

bool computeOrthophoto(BilSequenceAcquisitionData *bilSequence, InputDtm* pInputDtm, QString const& pOutFile) {

    if (bilSequence == nullptr) {
        return false;
    }

    //get options
    StereoVisionApp::StereoVisionApplication* app = StereoVisionApp::StereoVisionApplication::GetAppInstance();

    if (app == nullptr) {
        return false;
    }

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();
    StereoVisionApp::Project* proj = bilSequence->getProject();

    if (proj == nullptr) {
        return false;
    }

    InputDtm* inputDtm = pInputDtm;
    QString outFile = pOutFile;

    double targetGsd = 2.0;

    int minBilLine = -1;
    int maxBilLine = -1;

    bool useOptimizedTrajectory = true;
    bool useOptimizedCamera = true;
    bool useOptimizedLeverArm = true;

    int nLines = bilSequence->nLinesInSequence();

    if (mw != nullptr) {
        ExportOrthoPhotoOptionsDialog dialog(mw);

        dialog.setLineFileId(nLines);

        int code = dialog.exec();

        if (code == QDialog::Rejected) {
            return false;
        }

        inputDtm = proj->getDataBlock<InputDtm>(dialog.selectedDtmIdx());
        outFile = dialog.outFile();

        minBilLine = dialog.minLineId();
        maxBilLine = dialog.maxLineId();

        useOptimizedTrajectory = dialog.useOptimizedTrajectory();
        useOptimizedCamera = dialog.useOptimizedCamera();
        useOptimizedLeverArm = dialog.useOptimizedLeverArm();

        targetGsd = dialog.getTargetGSD();
    }

    if (inputDtm == nullptr) {
        return false;
    }

    if (outFile.isEmpty()) {
        return false;
    }

    RectifyBilSeqToOrthoSteppedProcess* processor = new RectifyBilSeqToOrthoSteppedProcess();
    processor->configure(bilSequence, inputDtm, outFile);
    processor->setMinAndMaxLineId(minBilLine, maxBilLine);
    processor->useOptimizedTrajectory(useOptimizedTrajectory);
    processor->useOptimizedCamera(useOptimizedCamera);
    processor->useOptimizedLeverArm(useOptimizedLeverArm);
    processor->setTargetGSD(targetGsd);

    QThread* t = new QThread();

    processor->moveToThread(t);
    QObject::connect(processor, &QObject::destroyed, t, &QThread::quit);
    QObject::connect(t, &QThread::finished, t, &QObject::deleteLater);

    if (mw != nullptr) {

        StereoVisionApp::StepProcessMonitorBox* box = new StereoVisionApp::StepProcessMonitorBox(mw);
        box->setWindowFlag(Qt::Dialog);
        box->setWindowModality(Qt::WindowModal);
        box->setWindowTitle(QObject::tr("Exporting orthophoto"));

        box->setProcess(processor);

        QObject::connect(box, &QObject::destroyed, processor, &QObject::deleteLater);

        box->show();

    } else {

        processor->deleteWhenDone(true);
    }

    t->start();
    processor->run();

    return true;
}

bool showCovariance(BilSequenceAcquisitionData *bilSequence) {

    QTextStream out(stdout);

    if (bilSequence == nullptr) {
        return false;
    }

    //get options
    StereoVisionApp::StereoVisionApplication* app = StereoVisionApp::StereoVisionApplication::GetAppInstance();

    if (app == nullptr) {
        return false;
    }

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();
    StereoVisionApp::Project* proj = bilSequence->getProject();

    if (mw == nullptr or proj == nullptr) {
        return false;
    }

    QVector<QString> files =  bilSequence->getBilFiles().toVector();

    Eigen::MatrixXd XXt;
    Eigen::VectorXd X;

    Eigen::VectorXd meanEst;

    int64_t nElems = 0;
    int64_t nSamplesAdded = 0;

    StereoVisionApp::Editor* editor = mw->openEditor(StereoVisionApp::ImageViewer::ImageViewerClassName);
    StereoVisionApp::ImageViewer* imageViewer = qobject_cast<StereoVisionApp::ImageViewer*>(editor);

    if (imageViewer == nullptr) {
        return false;
    }

    int rFileIdx = files.size()/2;

    //set a file from mid sequence as first, as it would be more representative of the spetrum in the flight
    QString randomFile = files[rFileIdx];
    files[rFileIdx] = files[0];
    files[0] = randomFile;

    for (int f = 0; f < files.size(); f += 10) {

        QString & file = files[f];

        out << "Reading bil file: " << file << Qt::endl;

        Multidim::Array<float,3> spectral_data = read_envi_bil_to_float(file.toStdString());

        if (spectral_data.empty()) {
            out << "Image is empty, or could not read image data!" << Qt::endl;
            return false;
        }

        out << "Data loaded" << Qt::endl;

        int nLines = spectral_data.shape()[LineAxis];
        int nSamples = spectral_data.shape()[SamplesAxis];
        int nBands = spectral_data.shape()[BandsAxis];

        out << "nLines: " << nLines << Qt::endl;
        out << "nSamples: " << nSamples << Qt::endl;
        out << "nBands: " << nBands << Qt::endl;

        nElems += nLines*nSamples;

        //first element
        if (XXt.size() == 0) {

            XXt.resize(nBands, nBands);
            XXt.setConstant(0);

            X.resize(nBands, 1);
            X.setConstant(0);

            meanEst.resize(nBands, 1);
            meanEst.setConstant(0);

            //compute a mean estimate for numerical stability of the algorithm

            int n = 0;

            for (int i = 0; i < nLines; i += 100) {
                for (int j = 0; j < nSamples; j += 20) {

                    Eigen::VectorXd Xtmp;

                    Xtmp.resize(nBands, 1);

                    for (int id1 = 0; id1 < nBands; id1++) {

                        std::array<int,3> idx1;
                        idx1[LineAxis] = i;
                        idx1[SamplesAxis] = j;
                        idx1[BandsAxis] = id1;

                        float v1 = spectral_data.valueUnchecked(idx1);

                        Xtmp[id1] = v1;
                    }

                    meanEst += Xtmp;
                    n++;

                }
            }

            meanEst /= n;
        }

        for (int i = 0; i < nLines; i += 500) {
            for (int j = 0; j < nSamples; j += 100) {

                Eigen::VectorXd Xtmp;

                Xtmp.resize(nBands, 1);

                for (int id1 = 0; id1 < nBands; id1++) {

                    std::array<int,3> idx1;
                    idx1[LineAxis] = i;
                    idx1[SamplesAxis] = j;
                    idx1[BandsAxis] = id1;

                    float v1 = spectral_data.valueUnchecked(idx1);

                    Xtmp[id1] = v1;
                }

                Xtmp -= meanEst; //numerical stability

                X += Xtmp;
                XXt += Xtmp*Xtmp.transpose();

                nSamplesAdded += 1;

            }
        }

    }

    Eigen::MatrixXd cov = 1/(static_cast<double>(nSamplesAdded)-1)*(XXt - X*X.transpose()/static_cast<double>(nSamplesAdded));
    int nBands = cov.rows();

    Multidim::Array<double, 2> covImg(nBands, nBands);

    double maxCov = 0;

    for (int i = 0; i < nBands; i++) {
        for (int j = 0; j < nBands; j++) {
            covImg.atUnchecked(i,j) = cov(i,j)/(std::sqrt(cov(i,i))*std::sqrt(cov(j,j)));

            if (cov(i,j) > maxCov) {
                maxCov = cov(i,j);
            }
        }
    }

    StereoVisionApp::ImageDataDisplayAdapter* covDataDisplay = new StereoVisionApp::ImageDataDisplayAdapter(imageViewer);

    std::function<QColor(float)> gradient = [] (float prop) -> QColor {

        constexpr std::array<float, 3> color1 = {15,0,255};
        constexpr std::array<float, 3> color2 = {0,255,0};
        constexpr std::array<float, 3> color3 = {255,255,0};

        std::array<float, 3> c1 = (prop < 0.5) ? color1 : color2;
        std::array<float, 3> c2 = (prop < 0.5) ? color2 : color3;

        float propLocal = 2*prop;

        if (propLocal >= 1) {
            propLocal -= 1;
        }

        if (propLocal < 0) {
            propLocal = 0;
        } if (propLocal > 1) {
            propLocal = 1;
        }

        float p1 = 1 - propLocal;
        float p2 = propLocal;

        std::array<float, 3> colorOut = {p1*c1[0] + p2*c2[0],
                                         p1*c1[1] + p2*c2[1],
                                         p1*c1[2] + p2*c2[2]};

        return QColor(colorOut[0], colorOut[1], colorOut[2]);
    };

    covDataDisplay->setGradient(gradient);

    bool logConvert = false;
    covDataDisplay->setImageFromArray(covImg, 1., -1., logConvert);

    imageViewer->setImage(covDataDisplay, true);

    return true;

}

bool setBilSequenceTrajectory(BilSequenceAcquisitionData *bilSequence, qint64 trajId) {

    if (bilSequence == nullptr) {
        return false;
    }

    StereoVisionApp::Project* project = bilSequence->getProject();

    if (project == nullptr) {
        return false;
    }

    StereoVisionApp::Trajectory* traj = project->getDataBlock<StereoVisionApp::Trajectory>(trajId);

    if (traj == nullptr) {

        StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

        if (mw == nullptr) {
            return false;
        }

        QVector<qint64> trajIdxs = project->getIdsByClass(StereoVisionApp::Trajectory::staticMetaObject.className());
        QStringList names;

        for (qint64 id : trajIdxs) {
            names << project->getById(id)->objectName();
        }

        bool ok = true;
        QString selected = QInputDialog::getItem(mw, QObject::tr("Get trajectory"), QObject::tr("trajectory"), names, 0, false, &ok);

        if (!ok) {
            return false;
        }

        int idx = names.indexOf(selected);

        if (idx < 0 or idx >= trajIdxs.size()) {
            return false;
        }

        qint64 trajId = trajIdxs[idx];

        traj = project->getDataBlock<StereoVisionApp::Trajectory>(trajId);

    }

    if (traj == nullptr) {
        return false;
    }

    bilSequence->assignTrajectory(traj->internalId());

    return true;

}

bool listBilSequencesWithLandmark(qint64 pLmId, StereoVisionApp::Project* p) {

    if (p == nullptr) {
        qDebug() << "missing project";
        return false;
    }

    StereoVisionApp::Landmark* lm = p->getDataBlock<StereoVisionApp::Landmark>(pLmId);

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    if (lm == nullptr and mw != nullptr) {

        QLineEdit::EchoMode echoMode = QLineEdit::Normal;
        QString text = "";
        bool ok = true;

        QString inLmName = QInputDialog::getText(mw, "Landmark name", "Landmark name", echoMode, text, &ok);

        if (!ok) {
            return true;
        }

        lm = qobject_cast<StereoVisionApp::Landmark*>(p->getByName(inLmName, StereoVisionApp::Landmark::staticMetaObject.className()));
    }

    if (lm == nullptr) {
        qDebug() << "missing landmark";
        return false;
    }

    qint64 lmId = lm->internalId();

    QTextStream out(stdout);

    out << "Listing images containing landmark \"" << lm->objectName() << "\":\n";

    QVector<qint64> seqsIdxs = p->getIdsByClass(BilSequenceAcquisitionData::staticMetaObject.className());

        for (qint64 seqIdx : seqsIdxs) {

            BilSequenceAcquisitionData* seq = p->getDataBlock<BilSequenceAcquisitionData>(seqIdx);

            if (seq == nullptr) {
                continue;
            }

        QVector<BilSequenceLandmark*> lms = seq->getBilSequenceLandmarkByLandmarkId(lmId);

        if (lms.empty()) {
            continue;
        }

        out << "\t" << seq->objectName() << "\n";
    }

    out << "\n";
    out.flush();

    return 0;
}

bool initBilSequencesTiePoints() {

    QTextStream out(stdout);

    out << "init Bil Sequences Tie Points" << Qt::endl;

    //get options
    StereoVisionApp::StereoVisionApplication* app = StereoVisionApp::StereoVisionApplication::GetAppInstance();

    if (app == nullptr) {
        return false;
    }

    StereoVisionApp::Project* project = app->getCurrentProject();

    if (project == nullptr) {
        return false;
    }

    StereoVision::Geometry::AffineTransform<double> ecef2local = project->ecef2local();
    StereoVision::Geometry::AffineTransform<double> local2ecef(ecef2local.R.inverse(),
                                                              -ecef2local.R.inverse()*ecef2local.t);

    QVector<qint64> bilSeqIdxs = project->getIdsByClass(BilSequenceAcquisitionData::staticMetaObject.className());

    struct LmPointInfo{qint64 seqId; qint64 seqlmid;};

    QMap<qint64,QVector<LmPointInfo>> pointsInfos;

    for (qint64 bilSeqId : bilSeqIdxs) {

        BilSequenceAcquisitionData* bilSeq = project->getDataBlock<BilSequenceAcquisitionData>(bilSeqId);

        if (bilSeq == nullptr) {
            continue;
        }

        QVector<qint64> bilLandmarksIdxs = bilSeq->listTypedSubDataBlocks(BilSequenceLandmark::staticMetaObject.className());

        for (qint64 bilLmId : bilLandmarksIdxs) {

            BilSequenceLandmark* lm = bilSeq->getBilSequenceLandmark(bilLmId);

            if (lm == nullptr) {
                continue;
            }

            qint64 lmId = lm->attachedLandmarkid();

            pointsInfos[lmId].push_back({bilSeqId, bilLmId});

        }
    }

    QList<qint64> selectedLmIdxs = pointsInfos.keys();

    out << "Candidate points: ";

    for (qint64 id : selectedLmIdxs) {
        out << id << " ";
    }

    out << Qt::endl;

    QVector<int> processedLmIdxs;

    for (qint64 lmId : selectedLmIdxs) {

        StereoVisionApp::Landmark* lm = project->getDataBlock<StereoVisionApp::Landmark>(lmId);

        if (lm == nullptr) {
            out << "\t" << "Could no load lm: " << lmId << "! Skipping" << Qt::endl;
            continue;
        }

        if (lm->hasOptimizedParameters() or pointsInfos[lmId].size() < 2) { // initial solution already set
            out << "\t" << "Solution already set for lm: " << lmId << "! Skipping" << Qt::endl;
            continue;
        }

        int nMeasures = pointsInfos[lmId].size();

        //We build a system of equations d x (x - t) = 0, where x is the coordinate of the landmark, d is the ray direction and p is the ray origin
        // (or, alternatively, d x x = d x p
        Eigen::Matrix<double,Eigen::Dynamic,3> A;
        Eigen::Matrix<double,Eigen::Dynamic,1> b;

        A.resize(3*nMeasures,3);
        b.resize(3*nMeasures,1);

        //used as check
        Eigen::Matrix<double,Eigen::Dynamic,3> d;
        d.resize(nMeasures,3);
        Eigen::Matrix<double,Eigen::Dynamic,3> p;
        p.resize(nMeasures,3);

        bool ok = true;

        for (int i = 0; i < pointsInfos[lmId].size(); i++) {

            LmPointInfo& lmInfos = pointsInfos[lmId][i];

            BilSequenceAcquisitionData* bilSeq = project->getDataBlock<BilSequenceAcquisitionData>(lmInfos.seqId);

            if (bilSeq == nullptr) {
                out << "\t" << "Could no load bil sequence " << lmInfos.seqId << " for lm: " << lmId << "! Skipping" << Qt::endl;
                ok = false;
                break;
            }

            BilSequenceLandmark* lm = bilSeq->getBilSequenceLandmark(lmInfos.seqlmid);

            if (lm == nullptr) {
                out << "\t" << "Could no load associated image landmark in sequence " << lmInfos.seqId << " for lm: " << lmId << "! Skipping" << Qt::endl;
                ok = false;
                break;
            }

            StereoVisionApp::StatusOptionalReturn<Eigen::Matrix<double,3,2>> rayInfos = lm->getRayInfos();

            if (!rayInfos.isValid()) {
                out << "\t" << "Could no load associated ray infos in sequence " << lmInfos.seqId << " for lm: " << lmId
                    << "! Skipping (error message is \"" << rayInfos.errorMessage() << "\")" << Qt::endl;
                ok = false;
                break;
            }

            d.row(i) = rayInfos.value().col(1);
            p.row(i) = rayInfos.value().col(0);

            A.block<3,3>(i*3,0) = StereoVision::Geometry::skew<double>(rayInfos.value().col(1));

            b.block<3,1>(i*3,0) = rayInfos.value().col(1).cross(rayInfos.value().col(0));

        }

        if (!ok) {
            continue;
        }

        Eigen::Vector3d lsInteresctPos = A.matrix().colPivHouseholderQr().solve(b);

        //check that the projection is in front of all rays...
        Eigen::Matrix<double, Eigen::Dynamic,1> check = (d * ((-p).rowwise() + (lsInteresctPos.transpose())).transpose()).diagonal();

        if ((check.array() <= 0).any()) { //the rays intersection is behind some of the rays

            double distance = std::max<double>(10,(p.rowwise() - lsInteresctPos.transpose()).rowwise().norm().mean());

            lsInteresctPos = (p + distance*(d.rowwise().normalized())).colwise().mean().transpose().eval();

            Eigen::Matrix<double, Eigen::Dynamic,1> check = (d * ((-p).rowwise() + (lsInteresctPos.transpose())).transpose()).diagonal();

            if ((check.array() <= 0).any()) { //pretty hard
                out << "Skipping point: " << lmId << " (cannot reproject in front of the cameras)" << Qt::endl;
                continue;
            }

        }

        constexpr bool optimized = true;
        lm->setPositionFromEcef(local2ecef*lsInteresctPos, optimized);

        processedLmIdxs.push_back(lmId);
    }

    out << "Processed points: ";

    for (int lmId : processedLmIdxs) {
        out << lmId << " ";
    }

    out << Qt::endl;

    return true;
}

bool openBilSequenceFolder(BilSequenceAcquisitionData *bilSequence) {

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    if (mw == nullptr) {
        return false;
    }

    if (bilSequence == nullptr) {
        QMessageBox::warning(mw,
                             QObject::tr("Could not open bil sequence directory"),
                             QObject::tr("Null bil sequence"));
        return false;
    }

    QStringList files = bilSequence->getBilFiles();

    QFileInfo fileInfo(files[0]);

    QDir dir = fileInfo.absoluteDir();

    if (!dir.exists()) {
        QMessageBox::warning(mw,
                             QObject::tr("Could not open bil sequence directory"),
                             QObject::tr("Directory %1 does not exist").arg(dir.absolutePath()));
        return false;
    }

    QDesktopServices::openUrl(dir.absolutePath());

    return true;

}

bool simulatePseudoPushBroomData() {

    enum RotationRepresentations {
        AngleAxis,
        Quaternion,
        EulerXYZ
    };

    using TimeSeq = StereoVisionApp::IndexedTimeSequence<std::array<float,3>, double>;

    struct GPSMeasurementInfos {
        StereoVisionApp::DataTable* dataTable;

        QString colTime;
        QString colPosX;
        QString colPosY;
        QString colPosZ;

        /*!
         * \brief configureFromColumnsSelection configure a GPSMeasurementInfos from a ColumnSelectionInfos
         * \param colSelectionInfos the column selection info struct
         * \return optionally an error message.
         */
        std::optional<QString> configureFromColumnsSelection(DataColumnsSelectionWidget::ColumnSelectionInfos const& colSelectionInfos) {

            if (colSelectionInfos.dataTable == nullptr) {
                return QObject::tr("Missing GPS data");
            }

            bool validGPSdata = true;
            QVector<QString> gpsDataColumns = colSelectionInfos.dataTable->columns();

            if (colSelectionInfos.variableType != DataColumnsSelectionWidget::Position or
                    !gpsDataColumns.contains(colSelectionInfos.indexingCol) or
                    colSelectionInfos.columnsNames.size() != 3) {
                validGPSdata = false;
            }

            if (validGPSdata) {
                for (QString const& colName : colSelectionInfos.columnsNames) {
                    if (!gpsDataColumns.contains(colName)) {
                        validGPSdata = false;
                    }
                }
            }

            if (!validGPSdata) {
                return QObject::tr("Invalid GPS data");
            }

            dataTable = colSelectionInfos.dataTable;
            colTime = colSelectionInfos.indexingCol;
            colPosX = colSelectionInfos.columnsNames[0];
            colPosY = colSelectionInfos.columnsNames[1];
            colPosZ = colSelectionInfos.columnsNames[2];

            return std::nullopt;
        }
        TimeSeq compileSequence() {

            if (dataTable == nullptr) {
                return TimeSeq();
            }

            QVector<QVariant> time = dataTable->getColumnData(colTime);
            QVector<QVariant> posx = dataTable->getColumnData(colPosX);
            QVector<QVariant> posy = dataTable->getColumnData(colPosY);
            QVector<QVariant> posz = dataTable->getColumnData(colPosZ);

            using ptT = TimeSeq::TimedElement;

            std::vector<ptT> sequence(time.size());

            for (int i = 0; i < time.size(); i++) {
                sequence[i].time = time[i].toFloat();
                sequence[i].val = {posx[i].toFloat(), posy[i].toFloat(), posz[i].toFloat()};
            }

            return TimeSeq(std::move(sequence));
        }
    };

    struct InitialOrientationInfos {
        StereoVisionApp::DataTable* dataTable;

        RotationRepresentations rotationRepresentation;

        QString colTime;
        QString colRotW;
        QString colRotX;
        QString colRotY;
        QString colRotZ;

        /*!
         * \brief configureFromColumnsSelection configure an InitialOrientationInfos from a ColumnSelectionInfos
         * \param colSelectionInfos the column selection info struct
         * \return optionally an error message.
         */
        std::optional<QString> configureFromColumnsSelection(DataColumnsSelectionWidget::ColumnSelectionInfos const& colSelectionInfos) {

            if (colSelectionInfos.dataTable == nullptr) {
                return QObject::tr("Missing Initial orientation data");
            }

            bool validInitialOrientationdata = true;
            QVector<QString> initialOrientationDataColumns = colSelectionInfos.dataTable->columns();

            if (colSelectionInfos.variableType != DataColumnsSelectionWidget::Orientation or
                    !initialOrientationDataColumns.contains(colSelectionInfos.indexingCol)) {
                validInitialOrientationdata = false;
            }

            if ((colSelectionInfos.angleRepType != DataColumnsSelectionWidget::Quaternion and colSelectionInfos.columnsNames.size() != 3)) {
                validInitialOrientationdata = false;
            }

            if ((colSelectionInfos.angleRepType == DataColumnsSelectionWidget::Quaternion and colSelectionInfos.columnsNames.size() != 4)) {
                validInitialOrientationdata = false;
            }

            if (validInitialOrientationdata) {
                for (QString const& colName : colSelectionInfos.columnsNames) {
                    if (!initialOrientationDataColumns.contains(colName)) {
                        validInitialOrientationdata = false;
                    }
                }
            }

            if (!validInitialOrientationdata) {
                return QObject::tr("Invalid Initial orientation data");
            }

            dataTable = colSelectionInfos.dataTable;
            colTime = colSelectionInfos.indexingCol;

            if (colSelectionInfos.angleRepType == DataColumnsSelectionWidget::Quaternion) {
                rotationRepresentation = Quaternion;
                colRotW = colSelectionInfos.columnsNames[0];
                colRotX = colSelectionInfos.columnsNames[1];
                colRotY = colSelectionInfos.columnsNames[2];
                colRotZ = colSelectionInfos.columnsNames[3];
            }

            if (colSelectionInfos.angleRepType == DataColumnsSelectionWidget::AxisAngle) {
                rotationRepresentation =  AngleAxis;
                colRotX = colSelectionInfos.columnsNames[0];
                colRotY = colSelectionInfos.columnsNames[1];
                colRotZ = colSelectionInfos.columnsNames[2];
            }

            if (colSelectionInfos.angleRepType == DataColumnsSelectionWidget::EulerXYZ) {
                rotationRepresentation =  EulerXYZ;
                colRotX = colSelectionInfos.columnsNames[0];
                colRotY = colSelectionInfos.columnsNames[1];
                colRotZ = colSelectionInfos.columnsNames[2];
            }

            return std::nullopt;
        }

        /*!
         * \brief compileSequence give the sequence of orientations as axis angles
         * \return the sequence represented as axis angles
         */
        TimeSeq compileSequence() {

            if (dataTable == nullptr) {
                return TimeSeq();
            }

            QVector<QVariant> time = dataTable->getColumnData(colTime);
            QVector<QVariant> rotw = dataTable->getColumnData(colRotW);
            QVector<QVariant> rotx = dataTable->getColumnData(colRotX);
            QVector<QVariant> roty = dataTable->getColumnData(colRotY);
            QVector<QVariant> rotz = dataTable->getColumnData(colRotZ);

            using ptT = TimeSeq::TimedElement;

            std::vector<ptT> sequence(time.size());

            for (int i = 0; i < time.size(); i++) {
                sequence[i].time = time[i].toFloat();

                switch (rotationRepresentation) {
                case AngleAxis:

                    sequence[i].val = {rotx[i].toFloat(), roty[i].toFloat(), rotz[i].toFloat()};
                    break;

                case Quaternion:
                {
                    Eigen::AngleAxis<double> axis;
                    axis = Eigen::Quaternion<double>(rotw[i].toFloat(), rotx[i].toFloat(), roty[i].toFloat(), rotz[i].toFloat());

                    Eigen::Vector3d raxis = axis.axis()*axis.angle();
                    sequence[i].val = {static_cast<float>(raxis.x()), static_cast<float>(raxis.y()), static_cast<float>(raxis.z())};
                }
                    break;

                case EulerXYZ:
                {
                    Eigen::AngleAxis<double> axis;
                    axis = Eigen::AngleAxis<double>(rotz[i].toFloat(), Eigen::Vector3d::UnitZ())*
                    Eigen::AngleAxis<double>(roty[i].toFloat(), Eigen::Vector3d::UnitY())*
                    Eigen::AngleAxis<double>(rotx[i].toFloat(), Eigen::Vector3d::UnitX());

                    Eigen::Vector3d raxis = axis.axis()*axis.angle();
                    sequence[i].val = {static_cast<float>(raxis.x()), static_cast<float>(raxis.y()), static_cast<float>(raxis.z())};
                }
                    break;
                }
            }

            return TimeSeq(std::move(sequence));
        }
    };

    QTextStream out(stdout);

    //get options
    StereoVisionApp::StereoVisionApplication* app = StereoVisionApp::StereoVisionApplication::GetAppInstance();

    if (app == nullptr) {
        return false;
    }

    StereoVisionApp::Project* project = app->getCurrentProject();

    if (project == nullptr) {
        return false;
    }

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    SimulatePushBroomTiePointsOptionDialog configDialog(project, mw);
    configDialog.setModal(true);
    configDialog.setWindowTitle(QObject::tr("Configure pseudo push broom data generation"));

    int code = configDialog.exec();

    if (code == QDialog::Rejected) {
        return false;
    }

    DataColumnsSelectionWidget::ColumnSelectionInfos orientationInfosColsSelection = configDialog.getsOrientationColsSelectionInfos();
    DataColumnsSelectionWidget::ColumnSelectionInfos positionInfosColsSelection = configDialog.getsPositionColsSelectionInfos();

    GPSMeasurementInfos positionInfos;
    auto errorMessage = positionInfos.configureFromColumnsSelection(positionInfosColsSelection);

    if (errorMessage.has_value()) {
        QMessageBox::warning(mw, QObject::tr("Unable to simulate GCP data"), errorMessage.value());
        return false;
    }

    InitialOrientationInfos orientationInfos;
    errorMessage = orientationInfos.configureFromColumnsSelection(orientationInfosColsSelection);

    if (errorMessage.has_value()) {
        QMessageBox::warning(mw, QObject::tr("Unable to simulate GCP data"), errorMessage.value());
        return false;
    }

    TimeSeq positionSequence = positionInfos.compileSequence();
    TimeSeq orientationSequence = orientationInfos.compileSequence();

    if (positionSequence.nPoints() <= 0 or orientationSequence.nPoints() <= 0) {
        QMessageBox::warning(mw, QObject::tr("Unable to simulate GCP data"), QObject::tr("Empty trajectory or orientation time sequence"));
        return false;
    }

    double startTime = std::max(positionSequence.sequenceStartTime(), orientationSequence.sequenceStartTime());
    double endTime = std::min(positionSequence.sequenceEndTime(), orientationSequence.sequenceEndTime());

    if (endTime <= startTime) {
        QMessageBox::warning(mw, QObject::tr("Unable to simulate GCP data"), QObject::tr("Non-aligned trajectory and orientation time sequences"));
        return false;
    }

    int nBands = configDialog.nBands();
    int nPoints = configDialog.nPoints();
    int nPixels = configDialog.nPixels();
    int fLen = configDialog.focalLength();

    QVector<qint64> oldLandmarksIdxs = project->getIdsByClass(StereoVisionApp::Landmark::staticMetaObject.className());
    QVector<qint64> oldBilSeqsIdxs = project->getIdsByClass(BilSequenceAcquisitionData::staticMetaObject.className());

    bool hasData = !oldLandmarksIdxs.isEmpty() or !oldBilSeqsIdxs.isEmpty();

    if (hasData) {
        int code = QMessageBox::question(mw,
                                         QObject::tr("Are you sure you want to regenerate a simulated problem?"),
                                         QObject::tr("All landmarks and bill sequence datablocks in the project will be replaced!"));

        if (code != QMessageBox::Yes and code != QMessageBox::Ok) {
            return false;
        }
    }

    for (qint64 landmarkId : oldLandmarksIdxs) {
        project->clearById(landmarkId);
    }

    for (qint64 bilId : oldBilSeqsIdxs) {
        project->clearById(bilId);
    }

    qint64 bilSeqId = project->createDataBlock(BilSequenceAcquisitionData::staticMetaObject.className());
    BilSequenceAcquisitionData* bilSeq = project->getDataBlock<BilSequenceAcquisitionData>(bilSeqId);

    if (bilSeq == nullptr) {
        QMessageBox::warning(mw, QObject::tr("Unable to simulate GCP data"), QObject::tr("Failure to create bilSeq datablock"));
        return false;
    }

    BilSequenceAcquisitionData::SequenceInfos seqInfos;
    seqInfos.fLen = fLen;
    seqInfos.initial_time = startTime;
    seqInfos.lineWidth = nPixels;
    seqInfos.nLines = nBands;
    seqInfos.time_per_line = (endTime - startTime)/nBands;

    bilSeq->setSequenceInfos(seqInfos);

    //occupancy cube
    std::array<float, 3> minCorner = positionSequence[0].val;
    std::array<float, 3> maxCorner = positionSequence[0].val;

    for (int i = 1; i < positionSequence.nPoints(); i++) {

        for (int j = 0; j < minCorner.size(); j++) {
            float val = positionSequence[i].val[j];

            if (val < minCorner[j]) {
                minCorner[j] = val;
            }

            if (val > maxCorner[j]) {
                maxCorner[j] = val;
            }
        }
    }

    int terrainW = 128;
    int terrainH = 128;

    float baseLevel = minCorner[2]; //min z value of the flight

    float meanSection = (maxCorner[1] + maxCorner[0] - minCorner[1] - minCorner[0])/2;

    std::uniform_real_distribution<float> xDistribution(minCorner[0], maxCorner[0]);
    std::uniform_real_distribution<float> yDistribution(minCorner[1], maxCorner[1]);

    float zAmpl = meanSection*0.1;

    int rSeed = configDialog.randomSeed();

    if (rSeed < 0) {
        std::random_device rd;
        rSeed = rd();
    }

    rSeed += nPixels + nPoints + nBands;

    int nodeSquareSide = 10;
    float spatialCorrelation = 0.8;

    Multidim::Array<float, 2> terrain = generateTerrainTexture(terrainW,
                                                               terrainH,
                                                               baseLevel-zAmpl,
                                                               baseLevel+zAmpl,
                                                               nodeSquareSide,
                                                               spatialCorrelation,
                                                               rSeed);
    Multidim::Array<std::vector<int>, 2> pointsIndex(terrainH, terrainW);

    for (int i = 0; i < terrainH; i++) {
        for (int j = 0; j < terrainW; j++) {
            pointsIndex.atUnchecked(i,j) = std::vector<int>();
        }
    }

    std::vector<std::array<float, 3>> randomPoints(nPoints);
    std::vector<qint64> lm_idxs(nPoints);
    std::vector<int> viewCount(nPoints, 0);

    std::default_random_engine re(rSeed);

    for (int pt = 0; pt < nPoints; pt++) {

        float xVal = xDistribution(re);
        float yVal = yDistribution(re);

        float iTerrainFracIdx = (xVal - minCorner[0])/(maxCorner[0] - minCorner[0]) * terrainH;
        float jTerrainFracIdx = (yVal - minCorner[1])/(maxCorner[1] - minCorner[1]) * terrainW;

        float zVal = StereoVision::Interpolation::interpolateValue<2, float, StereoVision::Interpolation::pyramidFunction<float, 2>, 1>
                (terrain, {iTerrainFracIdx, jTerrainFracIdx});

        randomPoints[pt] = {xVal, yVal, zVal};

        int iBin = std::floor(iTerrainFracIdx);
        int jBin = std::floor(jTerrainFracIdx);

        if (iBin >= terrainH) {
            iBin = terrainH-1;
        }

        if (jBin >= terrainW) {
            jBin = terrainW-1;
        }

        std::vector<int> & ptList = pointsIndex.atUnchecked(iBin, jBin);

        if (std::find(ptList.begin(), ptList.end(), pt) != ptList.end()) {
            out << "Somethign strange is hapenning" << Qt::endl;
        }

        pointsIndex.atUnchecked(iBin, jBin).push_back(pt);

        Eigen::Vector3f pointCoord(randomPoints[pt][0], randomPoints[pt][1], randomPoints[pt][2]);

        qint64 lm_id = project->createDataBlock(StereoVisionApp::Landmark::staticMetaObject.className());
        StereoVisionApp::Landmark* lm = project->getDataBlock<StereoVisionApp::Landmark>(lm_id);

        if (lm != nullptr) {

            lm->setObjectName(QObject::tr("SimulatedLM%1").arg(pt));

            lm->setXCoord(pointCoord[0]);
            lm->setYCoord(pointCoord[1]);
            lm->setZCoord(pointCoord[2]);

            lm_idxs[pt] = lm_id;
        } else {
            lm_idxs[pt] = -1;
        }

    }

    Eigen::Matrix3f cam2frame = Eigen::Matrix3f::Zero();

    cam2frame(0,0) = 1;
    cam2frame(1,1) = -1;
    cam2frame(2,2) = -1;


    for (int l = 0; l < seqInfos.nLines; l++) {
        double time = seqInfos.initial_time + l*seqInfos.time_per_line;

        auto interpolabePos = positionSequence.getValueAtTime(time);
        auto interpolabeOrient = orientationSequence.getValueAtTime(time);

        Eigen::Vector3f interpolatedPos;
        interpolatedPos.x() = interpolabePos.weightLower*interpolabePos.valLower[0] + interpolabePos.weightUpper*interpolabePos.valUpper[0];
        interpolatedPos.y() = interpolabePos.weightLower*interpolabePos.valLower[1] + interpolabePos.weightUpper*interpolabePos.valUpper[1];
        interpolatedPos.z() = interpolabePos.weightLower*interpolabePos.valLower[2] + interpolabePos.weightUpper*interpolabePos.valUpper[2];

        Eigen::Vector3f interpolatedOrient;
        interpolatedOrient.x() = interpolabeOrient.weightLower*interpolabeOrient.valLower[0] + interpolabeOrient.weightUpper*interpolabeOrient.valUpper[0];
        interpolatedOrient.y() = interpolabeOrient.weightLower*interpolabeOrient.valLower[1] + interpolabeOrient.weightUpper*interpolabeOrient.valUpper[1];
        interpolatedOrient.z() = interpolabeOrient.weightLower*interpolabeOrient.valLower[2] + interpolabeOrient.weightUpper*interpolabeOrient.valUpper[2];

        Eigen::Matrix3f R = StereoVision::Geometry::rodriguezFormula(interpolatedOrient);

        StereoVision::Geometry::AffineTransform<float> cam2world(R*cam2frame, interpolatedPos);
        StereoVision::Geometry::AffineTransform<float> world2cam(cam2world.R.transpose(), -cam2world.R.transpose()*cam2world.t);

        float scaleTerrainX2I = 1./(maxCorner[0] - minCorner[0]) * terrainH;
        float scaleTerrainY2J = 1./(maxCorner[1] - minCorner[1]) * terrainW;

        Eigen::Matrix3f w2t_scale = Eigen::Matrix3f::Zero();

        w2t_scale(0,0) = scaleTerrainX2I;
        w2t_scale(1,1) = scaleTerrainY2J;
        w2t_scale(2,2) = 1;

        Eigen::Vector3f w2t_delta(- minCorner[0]*scaleTerrainX2I, - minCorner[1]*scaleTerrainY2J, 0);
        StereoVision::Geometry::AffineTransform<float> world2terrain(w2t_scale, w2t_delta);

        StereoVision::Geometry::AffineTransform<float> cam2terrain = world2terrain*cam2world;


        float maxHeight = terrain.valueUnchecked(0,0);

        for (int i = 0; i < terrainH; i++) {
            for (int j = 0; j < terrainW; j++) {
                float val = terrain.valueUnchecked(i,j);

                if (val > maxHeight) {
                    maxHeight = val;
                }
            }
        }

        std::vector<std::array<int, 2>> lineCoords = terrainPixelsSeenByScannerLine(terrain,
                                                                                    cam2terrain,
                                                                                    seqInfos.fLen,
                                                                                    static_cast<float>(nPixels/2),
                                                                                    seqInfos.lineWidth,
                                                                                    maxHeight);

        std::set<std::array<int, 2>> treated;

        for (std::array<int, 2> const& coord : lineCoords) {

            if (treated.count(coord) > 0) {
                out << "Duplicated coord detected!" << Qt::endl;
            }

            treated.insert(coord);

            if (coord[0] < 0 or coord[1] < 0 or coord[0] >= pointsIndex.shape()[0] or coord[1] >= pointsIndex.shape()[1]) {
                continue;
            }

            std::vector<int> & ptList = pointsIndex.atUnchecked(coord);

            for (int ptId : ptList) {

                qint64 lm_id = lm_idxs[ptId];

                if (lm_id < 0) {
                    continue;
                }

                Eigen::Vector3f pointCoord(randomPoints[ptId][0],randomPoints[ptId][1], randomPoints[ptId][2]);

                Eigen::Vector3f pointFrameCoord = world2cam*pointCoord;

                if (pointFrameCoord.z() < 0) {
                    continue;
                }

                Eigen::Vector2f projected = pointFrameCoord.block<2,1>(0,0)/pointFrameCoord[2];

                projected *= fLen;
                projected[0] += static_cast<float>(nPixels/2);

                if (std::abs(projected[1]) < 0.5) {
                    //points detected
                    bilSeq->addBilSequenceLandmark(QPointF(projected[0], projected[1] + l), lm_id);
                }
            }

        }

    }

    return true;

}

bool estimateTimeDeltaRough(BilSequenceAcquisitionData *bilSequence) {

    QTextStream out(stdout);

    out << "Estimate bil sequence time delta:" << Qt::endl;

    if (bilSequence == nullptr) {
        out << "\tNull sequence provided, aborting!" << Qt::endl;
        return false;
    }

    StereoVisionApp::Project* project = bilSequence->getProject();

    if (project == nullptr) {
        out << "\tSequence provided not in a project, aborting!" << Qt::endl;
        return false;
    }

    StereoVisionApp::Trajectory* trajectory = bilSequence->getAssignedTrajectory();

    if (trajectory == nullptr) {
        out << "\tSequence provided has no assigned trajectory, aborting!" << Qt::endl;
        return false;
    }

    StereoVisionApp::Mounting* mounting = bilSequence->getAssignedMounting();

    if (mounting == nullptr) {
        out << "\tSequence provided has no assigned mounting, aborting!" << Qt::endl;
        return false;
    }

    StereoVisionApp::StatusOptionalReturn<StereoVisionApp::Trajectory::TimeTrajectorySequence> optTrajData =
            trajectory->loadTrajectoryProjectLocalFrameSequence();

    if (!optTrajData.isValid()) {
        out << "\t Could not load trajectory data! Message is: " << optTrajData.errorMessage() << Qt::endl;
        return false;
    }

    StereoVisionApp::Trajectory::TimeTrajectorySequence& trajData = optTrajData.value();

    bool optimized = true;
    std::vector<std::array<double, 3>> viewDirectionsSensor = bilSequence->getSensorViewDirections(optimized);

    if (viewDirectionsSensor.empty()) {
        out << "\t Could not load sensor view direction, aborting!" << Qt::endl;
        return false;
    }

    auto optPos = mounting->optPos();
    auto optRot = mounting->optRot();

    StereoVision::Geometry::RigidBodyTransform<double> sensor2body;

    if (!optPos.isSet() or !optRot.isSet()) {
        sensor2body.r.setZero();
        sensor2body.t.setZero();
    } else {
        sensor2body.r.x() = optRot.value(0);
        sensor2body.r.y() = optRot.value(1);
        sensor2body.r.z() = optRot.value(2);

        sensor2body.t.x() = optPos.value(0);
        sensor2body.t.y() = optPos.value(1);
        sensor2body.t.z() = optPos.value(2);
    }

    QVector<qint64> imlmids = bilSequence->listTypedSubDataBlocks(BilSequenceLandmark::staticMetaObject.className());

    struct TimingPair {
        double bilSeqY;
        double time;
        double dist;
    };

    QMap<qint64, TimingPair> optTimes;

    for (qint64 imlmid : imlmids) {

        BilSequenceLandmark* blm = bilSequence->getBilSequenceLandmark(imlmid);

        if (blm == nullptr) {
            continue;
        }

        TimingPair timingInfo;
        timingInfo.bilSeqY = blm->y().value();
        timingInfo.time = std::nan("");

        timingInfo.dist = std::numeric_limits<double>::infinity();

        qint64 lmid = blm->attachedLandmarkid();

        StereoVisionApp::Landmark* lm = project->getDataBlock<StereoVisionApp::Landmark>(lmid);

        if (lm == nullptr) {
            out << "\tSkipping missing landmark (id = " << lmid << ")" << Qt::endl;
            continue;
        }

        constexpr bool optimized = true;
        constexpr bool applyProjectLocalTransform = true;
        std::optional<Eigen::Vector3d> optLmPos = lm->getOptimizableCoordinates(optimized, applyProjectLocalTransform);

        if (!optLmPos.has_value()) {
            out << "\tSkipping landmark without optimized position (id = " << lmid << ")" << Qt::endl;
            continue;
        }

        Eigen::Vector3d lmPos = optLmPos.value();

        out << "\tStart treating bil landmark " << imlmid << " (lmid = " << lmid << " pos = " << lmPos.x() << " " << lmPos.y() << " " << lmPos.z() << ")" << Qt::endl;

        Eigen::Vector3d viewDirection;
        double x = blm->x().value();
        int xm = std::floor(x);
        int xp = std::ceil(x);

        double wm = 1;
        double wp = 0;

        if (xp < 0) {
            continue;
        }

        if (xm >= viewDirectionsSensor.size()) {
            continue;
        }

        if (xm < 0) {
            xm = xp;
        }

        if (xp >= viewDirectionsSensor.size()) {
            xp = xm;
        }

        if (xm != xp) {
            wm = xp - x;
            wp = x - xm;
        }

        for (int i = 0; i < 3; i++) {
            viewDirection[i] = wm*viewDirectionsSensor[xm][i] + wp*viewDirectionsSensor[xp][i];
        }

        for (int i = 0; i < trajData.nPoints(); i++) {
            auto trajNode = trajData[i];

            double& time = trajNode.time;
            StereoVision::Geometry::RigidBodyTransform<double>& body2local = trajNode.val;
            StereoVision::Geometry::RigidBodyTransform<double> sensor2local = body2local*sensor2body;

            Eigen::Vector3d viewDirectionLocal = StereoVision::Geometry::angleAxisRotate(sensor2local.r, viewDirection);
            Eigen::Vector3d initialPositionLocal = sensor2local.t;

            //We try to solve initialPositionLocal + l * viewDirectionLocal = lmPos

            double l = viewDirectionLocal.dot(lmPos - initialPositionLocal)/viewDirectionLocal.dot(viewDirectionLocal);

            Eigen::Vector3d approx = initialPositionLocal + l * viewDirectionLocal;
            double dist = (approx - lmPos).norm();

            if (dist < timingInfo.dist) {
                timingInfo.dist = dist;
                timingInfo.time = time;
            }

        }

        if (std::isfinite(timingInfo.time)) {
            optTimes[imlmid] = timingInfo;
        }

    }

    out << "\tSelected timing points: ";
    for (qint64 imlmid : imlmids) {
        if (!optTimes.contains(imlmid)) {
            continue;
        }

        out << "\n" << "\t\tLandmark " << imlmid << " y = " << optTimes[imlmid].bilSeqY << " t = " << optTimes[imlmid].time << " d = " << optTimes[imlmid].dist;
    }

    out << Qt::endl;

    Eigen::Matrix<double,Eigen::Dynamic,2> A;
    Eigen::Matrix<double,Eigen::Dynamic,1> b;

    A.resize(optTimes.size(),2);
    b.resize(optTimes.size(),1);

    int i = 0;

    for (qint64 imlmid : imlmids) {
        if (!optTimes.contains(imlmid)) {
            continue;
        }

        A(i,0) = 1;
        A(i,1) = optTimes[imlmid].bilSeqY;

        b[i] = optTimes[imlmid].time;

        i++;
    }

    Eigen::Vector2d solution = A.fullPivHouseholderQr().solve(b);

    out << "\n\t" << "t = " << solution[1] << " * y + " << solution[0] << "\n" << Qt::endl;

    int nLines = bilSequence->nLinesInSequence();

    constexpr int maxTestLines = 20;
    int step = nLines / maxTestLines;

    for (int i = 0; i < nLines; i += step) {
        double timePredicted = solution[1]*i + solution[0];
        double timeObserved = bilSequence->getTimeFromPixCoord(i);
        out << "\t" << "Line " << (i+1) << " predicted time = " << timePredicted << " observed time = " << timeObserved << " delta = " << (timePredicted - timeObserved) << Qt::endl;
    }

    out << Qt::endl;

    return true;

}


bool analyzeReprojections(BilSequenceAcquisitionData *bilSequence) {

    constexpr int UVCostFlags = StereoVisionApp::UVProjFlags::PlaneCost;
    using UVCost = StereoVisionApp::InvertPose<StereoVisionApp::UV2ParametrizedXYZCost<StereoVisionApp::PinholePushbroomUVProjector,UVCostFlags,1,1,6,6>,0>;
    using LeverArmCost = StereoVisionApp::LeverArm<UVCost,StereoVisionApp::Body2World|StereoVisionApp::Sensor2Body,0>;
    using PoseTransformCost = StereoVisionApp::PoseTransform<UVCost,StereoVisionApp::PoseTransformDirection::SourceToInitial,0>;
    using PoseTransformLeverArmCost = StereoVisionApp::PoseTransform<LeverArmCost,StereoVisionApp::PoseTransformDirection::SourceToInitial,0>;


    QString outFilePath = "";
    bool useCSVFormat = false;

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    if (mw != nullptr) {

        outFilePath = QFileDialog::getSaveFileName(mw, QObject::tr("Save reprojection errors to"));

        if (!outFilePath.isEmpty()) {
            useCSVFormat = true;
        }

    }

    QTextStream out(stdout);

    QFile outFile(outFilePath);
    if (!outFilePath.isEmpty()) {
        bool ok = outFile.open(QFile::WriteOnly);

        if (!ok) {
            return false;
        }

        out.setDevice(&outFile);
    }

    if (!useCSVFormat) {
        out << "Estimate bil sequence reprojections errors:" << Qt::endl;
    }

    if (bilSequence == nullptr) {
        out << "\tNull sequence provided, aborting!" << Qt::endl;
        return false;
    }

    StereoVisionApp::Project* project = bilSequence->getProject();

    if (project == nullptr) {
        out << "\tSequence provided not in a project, aborting!" << Qt::endl;
        return false;
    }

    double sensorWidth = bilSequence->getBilWidth();

    StereoVisionApp::Trajectory* trajectory = bilSequence->getAssignedTrajectory();

    if (trajectory == nullptr) {
        out << "\tSequence provided has no assigned trajectory, aborting!" << Qt::endl;
        return false;
    }

    StereoVisionApp::Mounting* mounting = bilSequence->getAssignedMounting();

    if (mounting == nullptr) {
        out << "\tSequence provided has no assigned mounting, aborting!" << Qt::endl;
        return false;
    }

    StereoVisionApp::StatusOptionalReturn<StereoVisionApp::Trajectory::TimeTrajectorySequence> optInitialTrajData =
        StereoVisionApp::StatusOptionalReturn<StereoVisionApp::Trajectory::TimeTrajectorySequence>::error(""); // = trajectory->loadTrajectoryProjectLocalFrameSequence();

    constexpr bool subsample = false;
    StereoVisionApp::StatusOptionalReturn<StereoVisionApp::Trajectory::TimeTrajectorySequence> optTrajData =
            trajectory->optimizedTrajectory(subsample);

    if (!optTrajData.isValid()) {
        out << "\t Could not load trajectory data! Message is: " << optTrajData.errorMessage() << Qt::endl;
        return false;
    }

    StereoVisionApp::Trajectory::TimeTrajectorySequence& trajData = optTrajData.value();

    bool optimized = true;
    std::vector<std::array<double, 3>> viewDirectionsSensor = bilSequence->getSensorViewDirections(optimized);

    if (viewDirectionsSensor.empty()) {
        out << "\t Could not load sensor view direction, aborting!" << Qt::endl;
        return false;
    }

    auto optPos = mounting->optPos();
    auto optRot = mounting->optRot();

    StereoVision::Geometry::RigidBodyTransform<double> sensor2body;

    if (!optPos.isSet() or !optRot.isSet()) {
        sensor2body.r.setZero();
        sensor2body.t.setZero();
    } else {
        sensor2body.r.x() = optRot.value(0);
        sensor2body.r.y() = optRot.value(1);
        sensor2body.r.z() = optRot.value(2);

        sensor2body.t.x() = optPos.value(0);
        sensor2body.t.y() = optPos.value(1);
        sensor2body.t.z() = optPos.value(2);
    }

    StereoVisionApp::PushBroomPinholeCamera* cam = bilSequence->getAssignedCamera();

    if (cam == nullptr) {
        out << "\t Bil sequence has no assigned camera, aborting!" << Qt::endl;
        return false;
    }

    double focalLenght = cam->optimizedFLen().value();

    if (!cam->optimizedFLen().isSet()) {
        focalLenght = cam->fLen().value();
    }

    double principalPoint = cam->opticalCenterX().value();
    if (optimized) {
        if (cam->optimizedOpticalCenterX().isSet()) {
            principalPoint = cam->optimizedOpticalCenterX().value();
        }
    }

    std::array<double,3> leverArmOrientation = {sensor2body.r.x(), sensor2body.r.y(), sensor2body.r.z()};
    std::array<double,3> leverArmPosition = {sensor2body.t.x(), sensor2body.t.y(), sensor2body.t.z()};

    std::array<double,6> horizontalDistortion;
    std::array<double,6> verticalDistortion;

    horizontalDistortion = {cam->a0().value(),
                            cam->a1().value(),
                            cam->a2().value(),
                            cam->a3().value(),
                            cam->a4().value(),
                            cam->a5().value()};
    verticalDistortion = {cam->b0().value(),
                          cam->b1().value(),
                          cam->b2().value(),
                          cam->b3().value(),
                          cam->b4().value(),
                          cam->b5().value()};

    if (optimized) {
        if (cam->optimizedAsAreSet()) {
        horizontalDistortion = {cam->optimizedA0().value(),
                                cam->optimizedA1().value(),
                                cam->optimizedA2().value(),
                                cam->optimizedA3().value(),
                                cam->optimizedA4().value(),
                                cam->optimizedA5().value()};
        }
        if (cam->optimizedBsAreSet()) {
        verticalDistortion = {cam->optimizedB0().value(),
                                cam->optimizedB1().value(),
                                cam->optimizedB2().value(),
                                cam->optimizedB3().value(),
                                cam->optimizedB4().value(),
                                cam->optimizedB5().value()};
        }
    }

    QVector<qint64> imlmids = bilSequence->listTypedSubDataBlocks(BilSequenceLandmark::staticMetaObject.className());

    if (useCSVFormat) {
        out << "Landmark(id),errorU,errorV" << Qt::endl;
    }

    for (qint64 imlmid : imlmids) {

        BilSequenceLandmark* blm = bilSequence->getBilSequenceLandmark(imlmid);

        if (blm == nullptr) {
            continue;
        }

        double time = bilSequence->getTimeFromPixCoord(blm->y().value());

        qint64 lmid = blm->attachedLandmarkid();

        StereoVisionApp::Landmark* lm = project->getDataBlock<StereoVisionApp::Landmark>(lmid);

        if (lm == nullptr) {
            out << "\tSkipping missing landmark (id = " << lmid << ")" << Qt::endl;
            continue;
        }

        constexpr bool optimized = true;
        constexpr bool applyProjectLocalTransform = true;
        std::optional<Eigen::Vector3d> optLmPos = lm->getOptimizableCoordinates(optimized, applyProjectLocalTransform);

        if (!optLmPos.has_value()) {
            out << "\tSkipping landmark without optimized position " << lm->objectName() << " (id = " << lmid << ")" << Qt::endl;
            continue;
        }

        Eigen::Vector3d& lmPos = optLmPos.value();

        int nearestId = trajData.nearestNodeIndex(time);
        auto interpolablePose = trajData.getValueAtTime(time);

        StereoVision::Geometry::RigidBodyTransform<double> body2world =
            StereoVision::Geometry::interpolateRigidBodyTransformOnManifold(
            interpolablePose.weightLower,
            interpolablePose.valLower,
            interpolablePose.weightUpper,
            interpolablePose.valUpper);

        StereoVision::Geometry::RigidBodyTransform<double> measure2node;

        //compute the local offset instead of interpolating, to match what was happening when the data was initialized.
        if (optInitialTrajData.isValid()) {

            body2world = trajData[nearestId].val;

            auto& initialTraj = optInitialTrajData.value();

            auto nodeInitialPose = initialTraj.getValueAtTime(trajData[nearestId].time);
            auto measureInitialPose = initialTraj.getValueAtTime(time);

            StereoVision::Geometry::RigidBodyTransform<double> node2worldInitial =
                StereoVision::Geometry::interpolateRigidBodyTransformOnManifold
                (nodeInitialPose.weightLower, nodeInitialPose.valLower,
                 nodeInitialPose.weightUpper, nodeInitialPose.valUpper);

            StereoVision::Geometry::RigidBodyTransform<double> measure2worldInitial =
                StereoVision::Geometry::interpolateRigidBodyTransformOnManifold
                (measureInitialPose.weightLower, measureInitialPose.valLower,
                 measureInitialPose.weightUpper, measureInitialPose.valUpper);

            StereoVision::Geometry::RigidBodyTransform<double> measure2node =
                node2worldInitial.inverse()*measure2worldInitial;
        }

        Eigen::Vector2d ptProjPos(blm->x().value(), 0);
        Eigen::Matrix2d ptProjStiffness = Eigen::Matrix2d::Identity();

        PoseTransformLeverArmCost projCost(measure2node,
            new StereoVisionApp::PinholePushbroomUVProjector(cam->imWidth()), ptProjPos, ptProjStiffness);

        std::array<double,3> poseOrientation = {body2world.r.x(), body2world.r.y(), body2world.r.z()};
        std::array<double,3> posePosition = {body2world.t.x(), body2world.t.y(), body2world.t.z()};
        std::array<double,3> pointData = {lmPos.x(), lmPos.y(), lmPos.z()};

        std::array<double,2> residuals;


        projCost(poseOrientation.data(),
                 posePosition.data(),
                 leverArmOrientation.data(),
                 leverArmPosition.data(),
                 pointData.data(),
                 &focalLenght,
                 &principalPoint,
                 horizontalDistortion.data(),
                 verticalDistortion.data(),
                 residuals.data());

        std::cout << "Input for projection: \"" << lm->objectName().toStdString() << "\"";
        std::cout << "\" r = " << poseOrientation[0] << "," << poseOrientation[1] << "," << poseOrientation[2];
        std::cout << " t = " << posePosition[0] << "," << posePosition[1] << "," << posePosition[2];
        std::cout << " lm = " << pointData[0] << "," << pointData[1] << "," << pointData[2];
        std::cout << " error = " << residuals[0] << "," << residuals[1] << std::endl;

        double errorU = residuals[0];
        double errorV = residuals[1];

        if (useCSVFormat) {
            out << lm->objectName() << "(" << lmid << ")," << errorU << "," << errorV << Qt::endl;
        } else {
            out << "\tLandmark " << lm->objectName() << "(" << lmid << "): error u = " << errorU << " error v = " << errorV << Qt::endl;
        }

    }

    return true;
}

bool exportTrajectoryWithBilMounting(BilSequenceAcquisitionData *bilSequence) {

    if (bilSequence == nullptr) {
        return false;
    }

    StereoVisionApp::Trajectory* traj = bilSequence->getAssignedTrajectory();

    if (traj == nullptr) {
        return false;
    }

    StereoVisionApp::Mounting* mounting = bilSequence->getAssignedMounting();

    StereoVision::Geometry::RigidBodyTransform<double> sensor2body;

    if (mounting != nullptr) {

        auto optPos = mounting->optPos();
        auto optRot = mounting->optRot();

        if (!optPos.isSet() or !optRot.isSet()) {
            sensor2body.r.setZero();
            sensor2body.t.setZero();
        } else {
            sensor2body.r.x() = optRot.value(0);
            sensor2body.r.y() = optRot.value(1);
            sensor2body.r.z() = optRot.value(2);

            sensor2body.t.x() = optPos.value(0);
            sensor2body.t.y() = optPos.value(1);
            sensor2body.t.z() = optPos.value(2);
        }
    }

    StereoVisionApp::exportTrajectory(traj, sensor2body);
    return true;
}

bool exportImageGeometry(BilSequenceAcquisitionData *bilSequence) {


    if (bilSequence == nullptr) {
        return false;
    }

    //get options
    StereoVisionApp::StereoVisionApplication* app = StereoVisionApp::StereoVisionApplication::GetAppInstance();

    if (app == nullptr) {
        return false;
    }

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();
    StereoVisionApp::Project* proj = bilSequence->getProject();

    if (proj == nullptr) {
        return false;
    }

    InputDtm* inputDtm = nullptr;
    QString outFile = "";

    double targetGsd = 2.0;

    int minBilLine = -1;
    int maxBilLine = -1;

    bool useOptimizedTrajectory = true;
    bool useOptimizedCamera = true;
    bool useOptimizedLeverArm = true;

    int nLines = bilSequence->nLinesInSequence();

    if (mw != nullptr) {
        ExportOrthoPhotoOptionsDialog dialog(mw);
        dialog.setWindowTitle(QObject::tr("Export image geometry"));

        dialog.setLineFileId(nLines);

        int code = dialog.exec();

        if (code == QDialog::Rejected) {
            return false;
        }

        inputDtm = proj->getDataBlock<InputDtm>(dialog.selectedDtmIdx());
        outFile = dialog.outFile();

        QFileInfo outInfos(outFile);
        outFile = outInfos.absoluteDir().path();

        minBilLine = dialog.minLineId();
        maxBilLine = dialog.maxLineId();

        useOptimizedTrajectory = dialog.useOptimizedTrajectory();
        useOptimizedCamera = dialog.useOptimizedCamera();
        useOptimizedLeverArm = dialog.useOptimizedLeverArm();

        targetGsd = dialog.getTargetGSD();
    }

    if (inputDtm == nullptr) {
        return false;
    }

    if (outFile.isEmpty()) {
        return false;
    }

    RectifyBilSeqToOrthoSteppedProcess* processor = new RectifyBilSeqToOrthoSteppedProcess(RectifyBilSeqToOrthoSteppedProcess::ExportImageGeometry);
    processor->configure(bilSequence, inputDtm, outFile);
    processor->setMinAndMaxLineId(minBilLine, maxBilLine);
    processor->useOptimizedTrajectory(useOptimizedTrajectory);
    processor->useOptimizedCamera(useOptimizedCamera);
    processor->useOptimizedLeverArm(useOptimizedLeverArm);
    processor->setTargetGSD(targetGsd);

    QThread* t = new QThread();

    processor->moveToThread(t);
    QObject::connect(processor, &QObject::destroyed, t, &QThread::quit);
    QObject::connect(t, &QThread::finished, t, &QObject::deleteLater);

    if (mw != nullptr) {

        StereoVisionApp::StepProcessMonitorBox* box = new StereoVisionApp::StepProcessMonitorBox(mw);
        box->setWindowFlag(Qt::Dialog);
        box->setWindowModality(Qt::WindowModal);
        box->setWindowTitle(QObject::tr("Exporting image geometry"));

        box->setProcess(processor);

        QObject::connect(box, &QObject::destroyed, processor, &QObject::deleteLater);

        box->show();

    } else {

        processor->deleteWhenDone(true);
    }

    t->start();
    processor->run();

    return true;
}

struct BilRectInfos {
    int start;
    int end;
    int directions;
};

std::optional<BilRectInfos> collectPreRectInfos(QWidget * parent,
                                                int nLines,
                                                std::optional<int> lineMin = std::nullopt,
                                                std::optional<int> lineMax = std::nullopt,
                                                std::optional<int> directions = std::nullopt) {

    BilRectInfos ret{.start=lineMin.value_or(0),
                     .end=lineMax.value_or(nLines),
                     .directions=directions.value_or(
                         PushBroomRelativeOffsets::OffsetsDirections::Both)};

    bool ok = true;

    QDialog optionsDialog(parent);
    QFormLayout layout(&optionsDialog);

    QSpinBox lineMinBox;
    QSpinBox lineMaxBox;

    QComboBox directionsBox;

    lineMinBox.setMinimum(-nLines);
    lineMinBox.setMaximum(nLines);

    lineMaxBox.setMinimum(-nLines+1);
    lineMaxBox.setMaximum(nLines);

    directionsBox.addItem(BilSequenceActionManager::tr("Horizontal"), PushBroomRelativeOffsets::OffsetsDirections::Horizontal);
    directionsBox.addItem(BilSequenceActionManager::tr("Vertical"), PushBroomRelativeOffsets::OffsetsDirections::Vertical);
    directionsBox.addItem(BilSequenceActionManager::tr("Both"), PushBroomRelativeOffsets::OffsetsDirections::Both);
    directionsBox.setCurrentIndex(2);

    QDialogButtonBox buttonBox(QDialogButtonBox::Ok|QDialogButtonBox::Cancel, &optionsDialog);

    QObject::connect(&buttonBox, &QDialogButtonBox::accepted, &optionsDialog, &QDialog::accept);
    QObject::connect(&buttonBox, &QDialogButtonBox::rejected, &optionsDialog, &QDialog::reject);

    if (!lineMin.has_value()) {
        layout.addRow(BilSequenceActionManager::tr("Range start line"), &lineMinBox);
    }

    if (!lineMax.has_value()) {
        layout.addRow(BilSequenceActionManager::tr("Range end line"), &lineMaxBox);
    }

    if (!directions.has_value()) {
        layout.addRow(BilSequenceActionManager::tr("Direction"), &directionsBox);
    }

    layout.addRow(&buttonBox);

    if (!lineMin.has_value() or !lineMax.has_value() or !directions.has_value()) {
        ok = optionsDialog.exec();
    }

    if (!ok) {
        return std::nullopt;
    }

    ret.start = lineMinBox.value();
    ret.end = lineMaxBox.value();
    ret.directions = directionsBox.currentData().toInt();

    if (ret.start < 0) {
        ret.start += nLines;
    }

    if (ret.end < 0) {
        ret.end += nLines;
    }

    if (ret.start > ret.end) {
        std::swap(ret.start, ret.end);
    }

    return ret;

}

struct BilRectificationDataOutput {
    Multidim::Array<float,3> rectifiedImage;
    Multidim::Array<bool,2> mask;
    PushBroomRelativeOffsets::AccumulatedShiftsInfos<float> shifts;
    std::vector<int> order;
};

StereoVisionApp::StatusOptionalReturn<BilRectificationDataOutput> loadRectifiedBillSequence(BilSequenceAcquisitionData* bilSequence, BilRectInfos const& rInfos, int verticalSearchRadius = -1) {

    using RType = StereoVisionApp::StatusOptionalReturn<BilRectificationDataOutput>;

    std::vector<int> channels = bilSequence->assumedRgbChannels();

    Multidim::Array<float, 3> data = bilSequence->getFloatBilData(rInfos.start, rInfos.end, channels);

    if (data.empty()) {
        return RType::error(qPrintable(BilSequenceActionManager::tr("Impossible to load bil raster data!")));
    }

    Multidim::Array<float, 3> normalized = StereoVision::ImageProcessing::normalizeImageChannels(data);

    int nLines = bilSequence->nLinesInSequence();

    constexpr bool verbose = true;

    int hWindow = 16;
    int vSearchRadius = nLines;
    float dx_pos_lambda = 1;

    std::vector<float> shifts(nLines-1);

    if (rInfos.directions | PushBroomRelativeOffsets::OffsetsDirections::Horizontal) {
        auto shiftsIt = PushBroomRelativeOffsets::estimatePushBroomHorizontalShiftBayesian<verbose>(normalized, hWindow, dx_pos_lambda);
        if (shiftsIt.convergence() != StereoVision::Converged) {
            return RType::error(qPrintable(BilSequenceActionManager::tr("Convergence error in horizontal rectification")));
        }
        shifts = std::move(shiftsIt.value());
    } else {
        std::fill(shifts.begin(), shifts.end(), 0);
    }

    PushBroomRelativeOffsets::AccumulatedShiftsInfos<float> accumulated =
        PushBroomRelativeOffsets::computeAccumulatedFromRelativeShifts(shifts);

    Multidim::Array<float, 3> horizontalRectified = PushBroomRelativeOffsets::computeHorizontallyRectifiedImage(normalized, shifts);
    constexpr int maskShrinkRadius = 5;
    Multidim::Array<bool, 2> horizontalRectifiedMask = PushBroomRelativeOffsets::computeHorizontallyRectifiedImageMask(normalized, shifts, maskShrinkRadius);

    std::vector<int> order = PushBroomRelativeOffsets::estimatePushBroomVerticalReorderBayesian<verbose>(normalized,
                                                                                                         accumulated.accumulatedShifts,
                                                                                                         hWindow,
                                                                                                         vSearchRadius);

    Multidim::Array<float, 3> finalImage = PushBroomRelativeOffsets::computeVerticallyReorderedImage(horizontalRectified, order);
    Multidim::Array<bool, 2> finalMask = PushBroomRelativeOffsets::computeVerticallyReorderedImage(horizontalRectifiedMask, order);

    for (int & l_id : order) {
        l_id += rInfos.start; //ensure lines are properly indexed.
    }

    return BilRectificationDataOutput{finalImage, finalMask, accumulated, order};
}

StereoVisionApp::StatusOptionalReturn<BilRectificationDataOutput> loadRectifiedBillSequence(BilSequenceAcquisitionData* bilSequence, QString const& cacheFile) {

    using RType = StereoVisionApp::StatusOptionalReturn<BilRectificationDataOutput>;

    if (cacheFile.isEmpty()) {
        return RType::error("Empty cache data path");
    }

    auto cacheInfos = PushBroomRelativeOffsets::RelativeShiftConverter::loadCachedRectificationInfos(cacheFile.toStdString());

    if (!cacheInfos.has_value()) {
        return RType::error("Invalid cache file used!");;
    }

    if (bilSequence == nullptr) {
        return RType::error("Null bill sequence passed!");
    }

    auto& shiftInfos = cacheInfos.value();

    int start = shiftInfos.verticalLinesMatch[0];
    int end = shiftInfos.verticalLinesMatch[0];

    for (int i = 1; i < shiftInfos.verticalLinesMatch.size(); i++) {
        int lid = shiftInfos.verticalLinesMatch[i];
        start = std::min(lid, start);
        end = std::max(lid, end);
    }

    end += 1;

    std::vector<int> croppedIdxs(shiftInfos.verticalLinesMatch.size());

    for (int i = 0; i < shiftInfos.verticalLinesMatch.size(); i++) {
        croppedIdxs[i] = shiftInfos.verticalLinesMatch[i]-start;
    }

    std::vector<int> channels = bilSequence->assumedRgbChannels();

    Multidim::Array<float, 3> data = bilSequence->getFloatBilData(start, end, channels);

    if (data.empty()) {
        return RType::error(qPrintable(BilSequenceActionManager::tr("Impossible to load bil raster data!")));
    }

    Multidim::Array<float, 3> normalized = StereoVision::ImageProcessing::normalizeImageChannels(data);

    constexpr bool shiftsAreAccumulated = true;
    Multidim::Array<float, 3> horizontalRectified = PushBroomRelativeOffsets::computeHorizontallyRectifiedImage<shiftsAreAccumulated>(normalized, shiftInfos.horizontalLinesOffsets);
    constexpr int maskShrinkRadius = 5;
    Multidim::Array<bool, 2> horizontalRectifiedMask = PushBroomRelativeOffsets::computeHorizontallyRectifiedImageMask<shiftsAreAccumulated>(normalized,
                                                                                                                       shiftInfos.horizontalLinesOffsets,
                                                                                                                       maskShrinkRadius);

    Multidim::Array<float, 3> finalImage = PushBroomRelativeOffsets::computeVerticallyReorderedImage(horizontalRectified, croppedIdxs);
    Multidim::Array<bool, 2> finalMask = PushBroomRelativeOffsets::computeVerticallyReorderedImage(horizontalRectifiedMask, croppedIdxs);

    PushBroomRelativeOffsets::AccumulatedShiftsInfos<float> horizontalShiftInfos;
    horizontalShiftInfos.accumulatedShifts = shiftInfos.horizontalLinesOffsets;
    horizontalShiftInfos.maxDelta = shiftInfos.horizontalLinesOffsets[0];
    horizontalShiftInfos.minDelta = shiftInfos.horizontalLinesOffsets[0];

    for (int i = 1; i < shiftInfos.horizontalLinesOffsets.size(); i++) {
        horizontalShiftInfos.maxDelta = std::max<int>(horizontalShiftInfos.maxDelta,
                                                      shiftInfos.horizontalLinesOffsets[i]);
        horizontalShiftInfos.minDelta = std::min<int>(horizontalShiftInfos.minDelta,
                                                      shiftInfos.horizontalLinesOffsets[i]);
    }

    return BilRectificationDataOutput{.rectifiedImage = finalImage,
                                      .mask = finalMask,
                                      .shifts = horizontalShiftInfos,
                                      .order = shiftInfos.verticalLinesMatch};
}

bool estimateBilShiftHorizontalAndVertical(BilSequenceAcquisitionData *bilSequence) {

    if (bilSequence == nullptr) {
        return false;
    }

    QWidget* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    QString dirPath = QStandardPaths::writableLocation(QStandardPaths::StandardLocation::PicturesLocation);
    QString filter = BilSequenceAcquisitionData::tr("Tiff Image (*.tiff)");

    QString saveFile = QFileDialog::getSaveFileName(mw, BilSequenceAcquisitionData::tr("Save rectified sequence to"), dirPath, filter);

    if (saveFile.isEmpty()) {
        return true;
    }

    if (!saveFile.endsWith(".tif", Qt::CaseInsensitive) and
        !saveFile.endsWith(".tiff", Qt::CaseInsensitive)) {
        saveFile += ".tiff";
    }

    QFileInfo saveFileInfos(saveFile);

    QFileInfo infos(saveFile);
    QString shiftSaveFile = infos.dir().filePath(infos.baseName() + "_shifts.csv");

    QString reorderSaveFile = infos.dir().filePath(infos.baseName() + "_reorder.csv");

    QString maskSaveFile = infos.dir().filePath(infos.baseName() + "_mask.tiff");

    int nLines = bilSequence->nLinesInSequence();

    std::optional<BilRectInfos> rInfosOpt  = collectPreRectInfos(mw,
                                                                nLines);

    if (!rInfosOpt.has_value()) {
        return false;
    }

    BilRectInfos const& rInfos = rInfosOpt.value();


    auto rectifiedOpt = loadRectifiedBillSequence(bilSequence, rInfos);

    if (!rectifiedOpt.isValid()) {

        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), rectifiedOpt.errorMessage());
        return false;
    }

    BilRectificationDataOutput const& rectified = rectifiedOpt.value();


    StereoVision::IO::writeImage<float>(saveFile.toStdString(), rectified.rectifiedImage);
    StereoVision::IO::writeImage<uint8_t>(maskSaveFile.toStdString(), rectified.mask);

    if (rInfos.directions & PushBroomRelativeOffsets::Vertical) {
        QFile outOrder(reorderSaveFile);

        if (!outOrder.open(QFile::WriteOnly)) {
            return false;
        }
        QTextStream outOrderStream(&outOrder);

        for (int idx : rectified.order) {
            outOrderStream << idx << "\n";
        }

        outOrderStream.flush();
    }

    if (rInfos.directions & PushBroomRelativeOffsets::Horizontal) {
        QFile outShifts(shiftSaveFile);

        if (!outShifts.open(QFile::WriteOnly)) {
            return false;
        }

        QTextStream outShiftsStream(&outShifts);

        for (float shift : rectified.shifts.accumulatedShifts) {
            outShiftsStream << shift << "\n";
        }

        outShiftsStream.flush();
    }

    return true;
}

bool exportBilShiftFromCache(BilSequenceAcquisitionData *bilSequence) {

    if (bilSequence == nullptr) {
        return false;
    }

    QWidget* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    QString cachePath = QFileDialog::getOpenFileName(mw,
                                                     BilSequenceAcquisitionData::tr("Load rectification cache file"));




    auto rectifiedOpt = loadRectifiedBillSequence(bilSequence, cachePath);

    if (!rectifiedOpt.isValid()) {

        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), rectifiedOpt.errorMessage());
        return false;
    }

    QString dirPath = QStandardPaths::writableLocation(QStandardPaths::StandardLocation::PicturesLocation);
    QString filter = BilSequenceAcquisitionData::tr("Tiff Image (*.tiff)");

    QString saveFile = QFileDialog::getSaveFileName(mw, BilSequenceAcquisitionData::tr("Save rectified sequence to"), dirPath, filter);

    if (saveFile.isEmpty()) {
        return true;
    }

    if (!saveFile.endsWith(".tif", Qt::CaseInsensitive) and
        !saveFile.endsWith(".tiff", Qt::CaseInsensitive)) {
        saveFile += ".tiff";
    }

    QFileInfo saveFileInfos(saveFile);

    QFileInfo infos(saveFile);
    QString shiftSaveFile = infos.dir().filePath(infos.baseName() + "_shifts.csv");

    QString reorderSaveFile = infos.dir().filePath(infos.baseName() + "_reorder.csv");

    QString maskSaveFile = infos.dir().filePath(infos.baseName() + "_mask.tiff");


    BilRectificationDataOutput const& rectified = rectifiedOpt.value();


    StereoVision::IO::writeImage<float>(saveFile.toStdString(), rectified.rectifiedImage);
    StereoVision::IO::writeImage<uint8_t>(maskSaveFile.toStdString(), rectified.mask);

    return true;
}


bool viewPreRectifiedBill(BilSequenceAcquisitionData *bilSequence, bool fromCached) {

    if (bilSequence == nullptr) {
        return false;
    }

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    if (mw == nullptr) {
        return false; //need main windows to display trajectory
    }

    if (fromCached) {

        QString cacheFile = QFileDialog::getOpenFileName(mw, BilSequenceActionManager::tr("Load cache file"));

        if (cacheFile.isEmpty()) {
            return true; //user cancelled
        }

        auto cacheInfos = PushBroomRelativeOffsets::RelativeShiftConverter::loadCachedRectificationInfos(cacheFile.toStdString());

        if (!cacheInfos.has_value()) {
            QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), BilSequenceActionManager::tr("Invalid cache file selected!"));
            return false;
        }

        auto& shiftInfos = cacheInfos.value();

        int start = shiftInfos.verticalLinesMatch[0];
        int end = shiftInfos.verticalLinesMatch[0];

        for (int i = 1; i < shiftInfos.verticalLinesMatch.size(); i++) {
            int lid = shiftInfos.verticalLinesMatch[i];
            start = std::min(lid, start);
            end = std::max(lid, end);
        }

        end += 1;

        std::vector<int> croppedIdxs(shiftInfos.verticalLinesMatch.size());

        for (int i = 0; i < shiftInfos.verticalLinesMatch.size(); i++) {
            croppedIdxs[i] = shiftInfos.verticalLinesMatch[i]-start;
        }

        //open editor

        StereoVisionApp::Editor* e = mw->openEditor(PreRectifiedBillViewEditor::staticMetaObject.className(),
                                                    QString("%1").arg(bilSequence->internalId()));

        PreRectifiedBillViewEditor* prbve = qobject_cast<PreRectifiedBillViewEditor*>(e);

        if (prbve == nullptr) {
            return false;
        }

        //since channels data have been normalized
        constexpr float whiteLevel = 1;
        constexpr float blackLevel = 0;

        std::vector<int> channels = bilSequence->assumedRgbChannels();
        Multidim::Array<float, 3> data = bilSequence->getFloatBilData(start, end, channels);

        Multidim::Array<float, 3> normalized = StereoVision::ImageProcessing::normalizeImageChannels(data);

        constexpr bool shiftsAreAccumulated = true;
        Multidim::Array<float, 3> horizontalRectified = PushBroomRelativeOffsets::computeHorizontallyRectifiedImage<shiftsAreAccumulated>(normalized, shiftInfos.horizontalLinesOffsets);

        Multidim::Array<float, 3> rectifiedImage = PushBroomRelativeOffsets::computeVerticallyReorderedImage(horizontalRectified, croppedIdxs);

        prbve->setImageFromArray(bilSequence,
                                 QVector<int>(shiftInfos.verticalLinesMatch.begin(), shiftInfos.verticalLinesMatch.end()),
                                 QVector<float>(shiftInfos.horizontalLinesOffsets.begin(), shiftInfos.horizontalLinesOffsets.end()),
                                 rectifiedImage,
                                 whiteLevel,
                                 blackLevel);


        return true;
    }

    int nLines = bilSequence->nLinesInSequence();

    std::optional<BilRectInfos> rInfosOpt  = collectPreRectInfos(mw,
                                                                nLines);

    if (!rInfosOpt.has_value()) {
        return false;
    }

    BilRectInfos const& rInfos = rInfosOpt.value();

    if (rInfos.start < 0 or rInfos.start >= nLines) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), BilSequenceActionManager::tr("Invalid lines indices"));
        return false;
    }

    if (rInfos.end < 0 or rInfos.end > nLines) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), BilSequenceActionManager::tr("Invalid lines indices"));
        return false;
    }

    if (rInfos.start == rInfos.end) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), BilSequenceActionManager::tr("Invalid lines indices"));
        return false;
    }

    if (rInfos.directions != PushBroomRelativeOffsets::OffsetsDirections::Vertical and
        rInfos.directions != PushBroomRelativeOffsets::OffsetsDirections::Horizontal and
        rInfos.directions != PushBroomRelativeOffsets::OffsetsDirections::Both)
    {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), BilSequenceActionManager::tr("Invalid direction"));
        return false;
    }

    auto rectifiedOpt = loadRectifiedBillSequence(bilSequence, rInfos);

    if (!rectifiedOpt.isValid()) {

        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), rectifiedOpt.errorMessage());
        return false;
    }

    BilRectificationDataOutput const& rectified = rectifiedOpt.value();

    //open editor

    StereoVisionApp::Editor* e = mw->openEditor(PreRectifiedBillViewEditor::staticMetaObject.className(),
                                                QString("%1").arg(bilSequence->internalId()));

    PreRectifiedBillViewEditor* prbve = qobject_cast<PreRectifiedBillViewEditor*>(e);

    if (prbve == nullptr) {
        return false;
    }

    //since channels data have been normalized
    constexpr float whiteLevel = 1;
    constexpr float blackLevel = 0;

    prbve->setImageFromArray(bilSequence,
                             QVector<int>(rectified.order.begin(), rectified.order.end()),
                             QVector<float>(rectified.shifts.accumulatedShifts.begin(), rectified.shifts.accumulatedShifts.end()),
                             rectified.rectifiedImage,
                             whiteLevel,
                             blackLevel);

    return true;


}

class DirectBillMatchBuilder : public StereoVisionApp::CornerMatchingEditor::MatchBuilder {
public:
    DirectBillMatchBuilder(BilSequenceAcquisitionData* seq, int startLine, int endLine) :
        _seq(seq),
        _startLine(startLine),
        _endLine(endLine)
    {
        _im_width = seq->getBilWidth();
    }
    virtual StereoVisionApp::Correspondences::Generic correspondanceFromUV(float u, float v) const {
        StereoVisionApp::Correspondences::Typed<StereoVisionApp::Correspondences::UVT> ret;
        ret.blockId = _seq->internalId();
        ret.u = u;
        ret.v = 0;
        ret.t = _seq->getTimeFromPixCoord(_startLine + v);
        if (std::isnan(ret.t)) { //put the line id, in case the timing cannot be determined.
            ret.t = _startLine + v;
        }
        return ret;
    }
    virtual QString targetTitle() const {
        return _seq->objectName() + "-lines" + QString("%1").arg(_startLine) + "-" + QString("%1").arg(_endLine);
    }
protected:
    BilSequenceAcquisitionData* _seq;
    int _startLine;
    int _endLine;
    double _im_width;
};

class PreRectifiedBillMatchBuilder : public StereoVisionApp::CornerMatchingEditor::MatchBuilder {
public:
    PreRectifiedBillMatchBuilder(BilSequenceAcquisitionData* seq,
                                 int startLine, int endLine,
                                 std::vector<int> && verticalLinesOrder,
                                 std::vector<float> && horizontalLinesOffsets) :
        _seq(seq),
        _startLine(startLine),
        _endLine(endLine),
        _shiftConverter(verticalLinesOrder,
                        horizontalLinesOffsets)
    {
        _im_width = seq->getBilWidth();
    }

    virtual StereoVisionApp::Correspondences::Generic correspondanceFromUV(float u, float v) const {
        StereoVisionApp::Correspondences::Typed<StereoVisionApp::Correspondences::UVT> ret;
        auto converted = _shiftConverter.mapToOriginalSequence(std::array<float,2>{u,v});
        ret.blockId = _seq->internalId();
        ret.u = converted[0];
        ret.v = 0;
        ret.t = _seq->getTimeFromPixCoord(_startLine + converted[1]);
        return ret;
    }
    virtual QString targetTitle() const {
        return _seq->objectName() + "-lines" + QString("%1").arg(_startLine) + "-" + QString("%1").arg(_endLine);
    }
protected:
    BilSequenceAcquisitionData* _seq;
    int _startLine;
    int _endLine;
    PushBroomRelativeOffsets::RelativeShiftConverter _shiftConverter;
    double _im_width;
};

bool cornerMatchRawBill(BilSequenceAcquisitionData *bilSequence, std::optional<int> lineMin, std::optional<int> lineMax) {

    if (bilSequence == nullptr) {
        return false;
    }

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    if (mw == nullptr) {
        return false; //need main windows to display trajectory
    }

    StereoVisionApp::Editor* editor = mw->openEditor(StereoVisionApp::CornerMatchingEditor::staticMetaObject.className());

    if (editor == nullptr) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not open corner matching editor"), BilSequenceActionManager::tr("Missing editor!"));
        return false;
    }

    StereoVisionApp::CornerMatchingEditor* cmte = qobject_cast<StereoVisionApp::CornerMatchingEditor*>(editor);

    if (cmte == nullptr) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not open corner matching editor"), BilSequenceActionManager::tr("Editor type mismatch!"));
        return false;
    }

    int nLines = bilSequence->nLinesInSequence();

    int start = lineMin.value_or(0);
    int end = lineMax.value_or(-1);

    bool ok = true;

    if (!lineMin.has_value()) {
        start = QInputDialog::getInt(mw, BilSequenceActionManager::tr("Range start line"), BilSequenceActionManager::tr("Line#"), start, -nLines, nLines-1, 1, &ok);
    }

    if (!ok) {
        return false;
    }

    if (!lineMax.has_value()) {
        end = QInputDialog::getInt(mw, BilSequenceActionManager::tr("Range end line"), BilSequenceActionManager::tr("Line#"), end, -nLines, nLines-1, 1, &ok);
    }

    if (!ok) {
        return false;
    }

    if (start < 0) {
        start += nLines;
    }

    if (end < 0) {
        end += nLines;
    }

    if (start < 0 or start >= nLines) {
        return false;
    }

    if (start < 0 or start >= nLines) {
        return false;
    }

    if (start == end) {
        return false;
    }

    if (start > end) {
        int tmp = start;
        start = end;
        end = tmp;
    }

    std::vector<int> channels = bilSequence->assumedRgbChannels();

    Multidim::Array<float, 3> data = bilSequence->getFloatBilData(start, end, channels);

    if (data.empty()) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not load bil sequence data"), BilSequenceActionManager::tr("Unknown error"));
        return false;
    }

    QString name = QString("%1_l%2-l%3").arg(bilSequence->objectName()).arg(start).arg(end);

    auto normalized = StereoVision::ImageProcessing::normalizeImageChannels(data);

    for (int i = 0; i < normalized.shape()[0]; i++) {
        for (int j = 0; j < normalized.shape()[1]; j++) {
            for (int k = 0; k < normalized.shape()[2]; k++) {
                normalized.atUnchecked(i,j,k) *= 255;
            }
        }
    }

    cmte->addImageData(name, normalized, new DirectBillMatchBuilder(bilSequence, start, end), 0, 1);
    return true;


}

bool cornerMatchPreRectifiedBill(BilSequenceAcquisitionData *bilSequence,
                                 std::optional<int> lineMin,
                                 std::optional<int> lineMax,
                                 std::optional<int> directions,
                                 const std::string &cacheFilePath,
                                 bool useCachedRectificationData) {

    if (bilSequence == nullptr) {
        return false;
    }

    StereoVisionApp::MainWindow* mw = StereoVisionApp::MainWindow::getActiveMainWindow();

    if (mw == nullptr) {
        return false; //need main windows to display trajectory
    }

    StereoVisionApp::Editor* editor = mw->openEditor(StereoVisionApp::CornerMatchingEditor::staticMetaObject.className());

    if (editor == nullptr) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not open corner matching editor"), BilSequenceActionManager::tr("Missing editor!"));
        return false;
    }

    StereoVisionApp::CornerMatchingEditor* cmte = qobject_cast<StereoVisionApp::CornerMatchingEditor*>(editor);

    if (cmte == nullptr) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not open corner matching editor"), BilSequenceActionManager::tr("Editor type mismatch!"));
        return false;
    }

    if (useCachedRectificationData) {

        QString cacheFile = QString::fromStdString(cacheFilePath);

        if (cacheFile.isEmpty()) {
            cacheFile = QFileDialog::getOpenFileName(mw, BilSequenceActionManager::tr("Load cache file"));
        }

        if (cacheFile.isEmpty()) {
            return true; //user cancelled
        }

        auto cacheInfos = PushBroomRelativeOffsets::RelativeShiftConverter::loadCachedRectificationInfos(cacheFile.toStdString());

        if (!cacheInfos.has_value()) {
            QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), BilSequenceActionManager::tr("Invalid cache file selected!"));
            return false;
        }

        auto& shiftInfos = cacheInfos.value();

        int start = shiftInfos.verticalLinesMatch[0];
        int end = shiftInfos.verticalLinesMatch[0];

        for (int i = 1; i < shiftInfos.verticalLinesMatch.size(); i++) {
            int lid = shiftInfos.verticalLinesMatch[i];
            start = std::min(lid, start);
            end = std::max(lid, end);
        }

        end += 1;

        std::vector<int> croppedIdxs(shiftInfos.verticalLinesMatch.size());

        for (int i = 0; i < shiftInfos.verticalLinesMatch.size(); i++) {
            croppedIdxs[i] = shiftInfos.verticalLinesMatch[i]-start;
        }

        //since channels data have been normalized
        constexpr float whiteLevel = 1;
        constexpr float blackLevel = 0;

        std::vector<int> channels = bilSequence->assumedRgbChannels();
        Multidim::Array<float, 3> data = bilSequence->getFloatBilData(start, end, channels);

        Multidim::Array<float, 3> normalized = StereoVision::ImageProcessing::normalizeImageChannels(data);

        constexpr bool shiftsAreAccumulated = true;
        Multidim::Array<float, 3> horizontalRectified = PushBroomRelativeOffsets::computeHorizontallyRectifiedImage<shiftsAreAccumulated>(normalized, shiftInfos.horizontalLinesOffsets);
        constexpr int maskShrinkRadius = 5;
        Multidim::Array<bool, 2> horizontalRectifiedMask = PushBroomRelativeOffsets::computeHorizontallyRectifiedImageMask<shiftsAreAccumulated>(normalized,
                                                                                                                           shiftInfos.horizontalLinesOffsets,
                                                                                                                           maskShrinkRadius);

        Multidim::Array<float, 3> rectifiedImage = PushBroomRelativeOffsets::computeVerticallyReorderedImage(horizontalRectified, croppedIdxs);

        Multidim::Array<bool, 2> rectifiedMask = PushBroomRelativeOffsets::computeVerticallyReorderedImage(horizontalRectifiedMask, croppedIdxs);


        QString name = QString("%1_l%2-l%3").arg(bilSequence->objectName()).arg(start).arg(end);

        cmte->addMaskedImageData(name, rectifiedImage, rectifiedMask,
                                 new PreRectifiedBillMatchBuilder(bilSequence, start, end,
                                                                std::move(shiftInfos.verticalLinesMatch),
                                                                std::move(shiftInfos.horizontalLinesOffsets)), 0, 1);


        return true;
    }

    int nLines = bilSequence->nLinesInSequence();

    int start = lineMin.value_or(0);
    int end = lineMax.value_or(-1);

    int dir = directions.value_or(PushBroomRelativeOffsets::OffsetsDirections::Both);

    std::optional<BilRectInfos> rInfosOpt  = collectPreRectInfos(editor,
                                                                nLines,
                                                                lineMin,
                                                                lineMax,
                                                                directions);

    if (!rInfosOpt.has_value()) {
        return false;
    }

    start = rInfosOpt.value().start;
    end = rInfosOpt.value().end;
    dir = rInfosOpt.value().directions;

    if (start < 0 or start >= nLines) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), BilSequenceActionManager::tr("Invalid lines indices"));
        return false;
    }

    if (end < 0 or end > nLines) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), BilSequenceActionManager::tr("Invalid lines indices"));
        return false;
    }

    if (start == end) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), BilSequenceActionManager::tr("Invalid lines indices"));
        return false;
    }

    if (dir != PushBroomRelativeOffsets::OffsetsDirections::Vertical and
        dir != PushBroomRelativeOffsets::OffsetsDirections::Horizontal and
        dir != PushBroomRelativeOffsets::OffsetsDirections::Both)
    {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"), BilSequenceActionManager::tr("Invalid direction"));
        return false;
    }

    std::vector<int> channels = bilSequence->assumedRgbChannels();

    Multidim::Array<float, 3> data = bilSequence->getFloatBilData(start, end, channels);

    if (data.empty()) {
        QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not load bil sequence data"), BilSequenceActionManager::tr("Unknown error"));
        return false;
    }

    nLines = data.shape()[0];

    QString name = QString("%1_l%2-l%3").arg(bilSequence->objectName()).arg(start).arg(end);

    auto normalized = StereoVision::ImageProcessing::normalizeImageChannels(data);

    constexpr bool verbose = true;

    int hWindow = 16;
    int verticalSearchRadius = nLines;
    float dx_pos_lambda = 1;

    std::vector<float> shifts(nLines-1);

    if (dir | PushBroomRelativeOffsets::OffsetsDirections::Horizontal) {
        auto shiftsIt = PushBroomRelativeOffsets::estimatePushBroomHorizontalShiftBayesian<verbose>(normalized, hWindow, dx_pos_lambda);
        if (shiftsIt.convergence() != StereoVision::Converged) {
            QMessageBox::warning(mw, BilSequenceActionManager::tr("Could not rectify bil sequence data"),
                                 BilSequenceActionManager::tr("Convergence error in horizontal rectification"));
            return false;
        }
        shifts = std::move(shiftsIt.value());
    } else {
        std::fill(shifts.begin(), shifts.end(), 0);
    }

    PushBroomRelativeOffsets::AccumulatedShiftsInfos<float> accumulated =
        PushBroomRelativeOffsets::computeAccumulatedFromRelativeShifts(shifts);

    Multidim::Array<float, 3> horizontalRectified = PushBroomRelativeOffsets::computeHorizontallyRectifiedImage(normalized, shifts);
    constexpr int maskShrinkRadius = 5;
    Multidim::Array<bool, 2> horizontalRectifiedMask = PushBroomRelativeOffsets::computeHorizontallyRectifiedImageMask(normalized, shifts, maskShrinkRadius);

    std::vector<int> order = PushBroomRelativeOffsets::estimatePushBroomVerticalReorderBayesian<verbose>(normalized,
                                                                                                         accumulated.accumulatedShifts,
                                                                                                         hWindow,
                                                                                                         verticalSearchRadius);

    Multidim::Array<float, 3> finalImage = PushBroomRelativeOffsets::computeVerticallyReorderedImage(horizontalRectified, order);
    Multidim::Array<bool, 2> finalMask = PushBroomRelativeOffsets::computeVerticallyReorderedImage(horizontalRectifiedMask, order);

    for (int i = 0; i < finalImage.shape()[0]; i++) {
        for (int j = 0; j < finalImage.shape()[1]; j++) {
            for (int k = 0; k < finalImage.shape()[2]; k++) {
                finalImage.atUnchecked(i,j,k) *= 255;
            }
        }
    }

    cmte->addMaskedImageData(name, finalImage, finalMask, new PreRectifiedBillMatchBuilder(bilSequence, start, end,
                                                                          std::move(order), std::move(accumulated.accumulatedShifts)), 0, 1);
    return true;
}

StereoVisionApp::StatusOptionalReturn<void> addBilSequenceHeadless(QMap<QString,QString> const& kwargs, QStringList const& argv) {

    StereoVisionApp::StereoVisionApplication* app = StereoVisionApp::StereoVisionApplication::GetAppInstance();

    if (app == nullptr) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("could not load app instance!");
    }

    StereoVisionApp::Project* p = app->getCurrentProject();

    if (p == nullptr) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("could not access any active project!");
    }

    //load the files

    QStringList const& filesPaths = argv;

    //other arguments

    QString name = "new bilsequence";

    if (kwargs.contains("name")) {
        name = kwargs["name"];
    }

    //create a bilsequence with the list
    qint64 id = p->createDataBlock(BilSequenceAcquisitionData::staticMetaObject.className());

    if (id < 0) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("could not create bilsequence in active project!");
    }

    BilSequenceAcquisitionData* sequence = p->getDataBlock<BilSequenceAcquisitionData>(id);

    if (sequence == nullptr) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("could not load bilsequence from active project!");
    }

    sequence->setBilSequence(filesPaths);
    sequence->setObjectName(name);

    return StereoVisionApp::StatusOptionalReturn<void>();
}

StereoVisionApp::StatusOptionalReturn<void> autoDetectBilSequencesTiePointsHeadless(QMap<QString,QString> const& kwargs, QStringList const& argv) {

    StereoVisionApp::StereoVisionApplication* app = StereoVisionApp::StereoVisionApplication::GetAppInstance();

    if (app == nullptr) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("could not load app instance!");
    }

    StereoVisionApp::Project* p = app->getCurrentProject();

    if (p == nullptr) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("could not access any active project!");
    }

    //images

    if (argv.size() < 2) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("Invalid number of arguments, expected at least two images");
    }

    QString const& sequence1UrlStr = argv[0];
    QString const& sequence2UrlStr = argv[1];

    QVector<qint64> sequence1Url = StereoVisionApp::DataBlock::decodeUrl(sequence1UrlStr);
    QVector<qint64> sequence2Url = StereoVisionApp::DataBlock::decodeUrl(sequence2UrlStr);

    BilSequenceAcquisitionData* seq1 = qobject_cast<BilSequenceAcquisitionData*>(p->getByUrl(sequence1Url));
    BilSequenceAcquisitionData* seq2 = qobject_cast<BilSequenceAcquisitionData*>(p->getByUrl(sequence2Url));

    if (seq1 == nullptr or seq2 == nullptr) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("Could not load bil sequences, invalid references! Are the datablock present in the project?");
    }

    int seq1LineStart = 0;
    int seq1LineEnd = -1;

    int seq2LineStart = 0;
    int seq2LineEnd = -1;

    if (argv.size() >= 3) {
        bool ok = true;
        seq1LineStart = argv[2].toInt(&ok);

        if (!ok) {
            return StereoVisionApp::StatusOptionalReturn<void>::error("invalid 3rd positional argument, expected seq1LineStart convertible to int)");
        }
    }

    if (argv.size() >= 4) {
        bool ok = true;
        seq1LineEnd = argv[3].toInt(&ok);

        if (!ok) {
            return StereoVisionApp::StatusOptionalReturn<void>::error("invalid 4th positional argument, expected seq1LineEnd convertible to int)");
        }
    }

    if (argv.size() >= 5) {
        bool ok = true;
        seq2LineStart = argv[4].toInt(&ok);

        if (!ok) {
            return StereoVisionApp::StatusOptionalReturn<void>::error("invalid 5th positional argument, expected seq2LineStart convertible to int)");
        }
    }

    if (argv.size() >= 6) {
        bool ok = true;
        seq2LineEnd = argv[5].toInt(&ok);

        if (!ok) {
            return StereoVisionApp::StatusOptionalReturn<void>::error("invalid 6th positional argument, expected seq2LineEnd convertible to int)");
        }
    }

    int nLines1 = seq1->nLinesInSequence();

    if (seq1LineStart < 0) {
        seq1LineStart = nLines1 + seq1LineStart;
    }

    if (seq1LineEnd < 0) {
        seq1LineEnd = nLines1 + seq1LineEnd;
    }

    int nLines2 = seq2->nLinesInSequence();

    if (seq2LineStart < 0) {
        seq2LineStart = nLines2 + seq2LineStart;
    }

    if (seq2LineEnd < 0) {
        seq2LineEnd = nLines2 + seq2LineEnd;
    }

    //matching pipeline configuration

    using ComputeType = float;

    using CornerDetecor = StereoVisionApp::HarrisCornerDetectorModule<ComputeType>;
    using MatchModule = StereoVisionApp::HungarianCornerMatchModule<ComputeType>;
    using InlierModule = StereoVisionApp::GenericInlinerSelectionModule<ComputeType>;

    using MatchingPipeline = StereoVisionApp::ModularSparseMatchingPipeline<ComputeType,
                                                           CornerDetecor,
                                                           MatchModule,
                                                           StereoVisionApp::GenericTiePointsRenfinementModule<ComputeType>,
                                                           StereoVisionApp::GenericInlinerSelectionModule<ComputeType>>;

    int lowPassRadius = 3;
    int nonMaxSupprRadius = 3;
    int maxNCorners = 1000;

    if (kwargs.contains("cornerLowPassRadius")) {
        bool ok = true;
        lowPassRadius = kwargs["cornerLowPassRadius"].toInt(&ok);

        if (!ok) {
            return StereoVisionApp::StatusOptionalReturn<void>::error("argument cornerLowPassRadius has invalid value (must be convertible to int)");
        }
    }

    if (kwargs.contains("cornerNonMaxSupprRadius")) {
        bool ok = true;
        nonMaxSupprRadius = kwargs["cornerNonMaxSupprRadius"].toInt(&ok);

        if (!ok) {
            return StereoVisionApp::StatusOptionalReturn<void>::error("argument cornerNonMaxSupprRadius has invalid value (must be convertible to int)");
        }
    }

    if (kwargs.contains("cornerMaxNCorners")) {
        bool ok = true;
        maxNCorners = kwargs["cornerMaxNCorners"].toInt(&ok);

        if (!ok) {
            return StereoVisionApp::StatusOptionalReturn<void>::error("argument cornerMaxNCorners has invalid value (must be convertible to int)");
        }
    }

    // not used at the moment
    constexpr int patchRadius = 100;
    constexpr int nSamples = 100;

    int nRansacIterations = 2000;

    if (kwargs.contains("ransacIterations")) {
        bool ok = true;
        nRansacIterations = kwargs["ransacIterations"].toInt(&ok);

        if (!ok) {
            return StereoVisionApp::StatusOptionalReturn<void>::error("argument ransacIterations has invalid value (must be convertible to int)");
        }
    }

    float ransacThreshold = 20;

    if (kwargs.contains("ransacThreshold")) {
        bool ok = true;
        float threshold = kwargs["ransacThreshold"].toFloat(&ok);

        if (!ok) {
            return StereoVisionApp::StatusOptionalReturn<void>::error("argument ransacThreshold has invalid value (must be convertible to float)");
        }
        ransacThreshold = threshold;
    }

    CornerDetecor* baseCornerDetectionModule = new CornerDetecor(lowPassRadius, nonMaxSupprRadius, maxNCorners);
    MatchModule* basePointsMatchingModule = new StereoVisionApp::HungarianCornerMatchModule<ComputeType>(patchRadius, nSamples);
    InlierModule* baseInlierModule = new StereoVisionApp::RansacPerspectiveInlinerSelectionModule<ComputeType>(nRansacIterations, ransacThreshold);

    MatchingPipeline matchingPipeline(baseCornerDetectionModule, basePointsMatchingModule, nullptr, baseInlierModule);
    //run the pipeline

    std::vector<int> channels = seq1->assumedRgbChannels();

    Multidim::Array<float,3> img1_data = seq1->getFloatBilData(seq1LineStart, seq1LineEnd, channels);

    if (img1_data.empty()) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("Could not load raster data from sequence 1!");
    }

    auto img1_normalized = StereoVision::ImageProcessing::normalizeImageChannels(img1_data);

    channels = seq2->assumedRgbChannels();

    Multidim::Array<float,3> img2_data = seq2->getFloatBilData(seq2LineStart, seq2LineEnd, channels);

    if (img2_data.empty()) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("Could not load raster data from sequence 2!");
    }

    auto img2_normalized = StereoVision::ImageProcessing::normalizeImageChannels(img2_data);

    matchingPipeline.setupPipeline(img1_normalized, img2_normalized);
    constexpr bool verbose = true;
    matchingPipeline.runAllSteps(verbose);

    if (!matchingPipeline.lastErrorMessage().isEmpty()) {
        return StereoVisionApp::StatusOptionalReturn<void>::error(qPrintable(QString("Error during matching process: %1").arg(matchingPipeline.lastErrorMessage())));
    }

    DirectBillMatchBuilder builder1(seq1, seq1LineStart, seq1LineEnd);
    DirectBillMatchBuilder builder2(seq2, seq2LineStart, seq2LineEnd);

    auto[uvs1, uvs2] = matchingPipeline.filteredCorners();

    auto status = StereoVisionApp::CorrespondencesSet::writeUVCorrespondancesToSet(&builder1, uvs1, &builder2, uvs2, p);

    if (!status.isValid()) {
        return StereoVisionApp::StatusOptionalReturn<void>::error(status.errorMessage());
    }

    if (kwargs.contains("outFile")) {
        QString outFile = kwargs["outFile"];

        QPixmap img1_pixmap = StereoVisionApp::pixmapFromImgdata(img1_normalized);
        QPixmap img2_pixmap = StereoVisionApp::pixmapFromImgdata(img2_normalized);

        QVector<QPointF> coords1(uvs1.size());
        QVector<QPointF> coords2(uvs2.size());

        for (int i = 0; i < coords1.size(); i++) {
            coords1[i] = QPointF(uvs1[i][1], uvs1[i][0]);
        }

        for (int i = 0; i < coords2.size(); i++) {
            coords2[i] = QPointF(uvs2[i][1], uvs2[i][0]);
        }

        return StereoVisionApp::exportCorrespondancesFromImages(
            outFile, builder1.targetTitle(), builder2.targetTitle(),
            img1_pixmap, img2_pixmap,
            coords1, coords2);
    }

    return StereoVisionApp::StatusOptionalReturn<void>();
}

StereoVisionApp::StatusOptionalReturn<void> addBillSequence2HeadlessTiePointDetector(QMap<QString,QString> const& kwargs, QStringList const& argv) {

    StereoVisionApp::StereoVisionApplication* app = StereoVisionApp::StereoVisionApplication::GetAppInstance();

    if (app == nullptr) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("could not load app instance!");
    }

    StereoVisionApp::Project* p = app->getCurrentProject();

    if (p == nullptr) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("could not access any active project!");
    }

    StereoVisionApp::HeadlessSparseMatchingPipelineInterface* interface = StereoVisionApp::getAppHeadlessSparseMatchingInterface();

    if (interface == nullptr) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("Impossible to load headless matching interface!");
    }

    //images

    if (argv.size() < 2) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("Invalid number of arguments, expected at least two images");
    }

    QString const& sequenceUrlStr = argv[0];

    QVector<qint64> sequenceUrl = StereoVisionApp::DataBlock::decodeUrl(sequenceUrlStr);

    BilSequenceAcquisitionData* seq = qobject_cast<BilSequenceAcquisitionData*>(p->getByUrl(sequenceUrl));

    if (seq == nullptr) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("Could not load bil sequence, invalid reference! Is the datablock present in the project?");
    }

    int seqLineStart = 0;
    int seqLineEnd = -1;

    if (argv.size() >= 2) {
        bool ok = true;
        seqLineStart = argv[1].toInt(&ok);

        if (!ok) {
            return StereoVisionApp::StatusOptionalReturn<void>::error("invalid 3rd positional argument, expected seqLineStart convertible to int)");
        }
    }

    if (argv.size() >= 3) {
        bool ok = true;
        seqLineEnd = argv[2].toInt(&ok);

        if (!ok) {
            return StereoVisionApp::StatusOptionalReturn<void>::error("invalid 4th positional argument, expected seqLineEnd convertible to int)");
        }
    }

    int nLines = seq->nLinesInSequence();

    if (seqLineStart < 0) {
        seqLineStart = nLines + seqLineStart;
    }

    if (seqLineEnd < 0) {
        seqLineEnd = nLines + seqLineEnd;
    }

    //load the data
    std::vector<int> channels = seq->assumedRgbChannels();

    Multidim::Array<float,3> img_data = seq->getFloatBilData(seqLineStart, seqLineEnd, channels);

    if (img_data.empty()) {
        return StereoVisionApp::StatusOptionalReturn<void>::error("Could not load raster data from sequence 1!");
    }

    auto img_normalized = StereoVision::ImageProcessing::normalizeImageChannels(img_data);

    DirectBillMatchBuilder* builder = new DirectBillMatchBuilder(seq, seqLineStart, seqLineEnd);

    interface->configureImageData(builder->targetTitle(), std::move(img_normalized), builder);

    return StereoVisionApp::StatusOptionalReturn<void>();
}

} // namespace PikaLTools
