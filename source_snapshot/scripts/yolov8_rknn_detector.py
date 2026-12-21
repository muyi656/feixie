#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""YOLOv8 RKNNLite detector for RK3588/Orange Pi.

The public API and detection dictionaries match the existing
``yolo_detector.py``.  Supported output layouts:

* Ultralytics flat output: [1, 4 + classes, anchors] (or transpose).
* Rockchip three-scale DFL output: 6/9 split tensors or 3 combined tensors.

The runtime post-processing only depends on NumPy and OpenCV, not PyTorch.
"""

import argparse
import os

import cv2
import numpy as np
from rknnlite.api import RKNNLite


TASK1_CLASS_NAMES=[
    "machine_gunner",
    "rocketeer",
    "multirotor",
    "fixed_wing",
    "truck",
    "air_defense",
    "tank",
    "helicopter",
    "fighter",
    "transport",
    "recon",
    "bomber",
]


class YOLODetector:
    def __init__(
        self,
        weight="task1_v4m_best.rknn",
        conf=0.40,
        nms=0.45,
        input_size=640,
        preprocess_mode="letterbox",
        class_names=None,
        output_format="auto",
        max_detections=300,
        letterbox_color=114,
    ):
        self.conf=max(0.0,min(float(conf),1.0))
        self.nms=max(0.0,min(float(nms),1.0))
        self.input_size=max(32,int(input_size))
        self.preprocess_mode=str(preprocess_mode).strip().lower()
        if self.preprocess_mode not in ("stretch","letterbox"):
            raise ValueError("preprocess_mode must be stretch or letterbox")

        if class_names is None:
            class_names=list(TASK1_CLASS_NAMES)
        elif isinstance(class_names,str):
            class_names=[
                item.strip() for item in class_names.split(",") if item.strip()
            ]
        self.classes=[str(item) for item in class_names]
        if not self.classes:
            raise ValueError("class_names must contain at least one class")

        self.output_format=str(output_format).strip().lower()
        if self.output_format not in ("auto","flat","dfl"):
            raise ValueError("output_format must be auto, flat or dfl")
        self.max_detections=max(1,int(max_detections))
        self.letterbox_color=max(0,min(int(letterbox_color),255))
        self._input_rank=None
        self._printed_output_shapes=False

        current_dir=os.path.dirname(os.path.abspath(__file__))
        model_path=(
            weight if os.path.isabs(weight)
            else os.path.join(current_dir,weight)
        )
        if not os.path.isfile(model_path):
            raise FileNotFoundError("RKNN model does not exist: %s" % model_path)

        self.rknn=RKNNLite()
        ret=self.rknn.load_rknn(model_path)
        if ret != 0:
            raise RuntimeError("RKNN model load failed, code=%s" % ret)
        ret=self.rknn.init_runtime()
        if ret != 0:
            self.rknn.release()
            self.rknn=None
            raise RuntimeError(
                "RKNN runtime initialization failed, code=%s" % ret
            )

        print("="*60)
        print("YOLOv8 RKNN model loaded:",model_path)
        print(
            "input=%dx%d preprocess=%s conf=%.2f nms=%.2f "
            "classes=%d output=%s"
            % (
                self.input_size,
                self.input_size,
                self.preprocess_mode,
                self.conf,
                self.nms,
                len(self.classes),
                self.output_format,
            )
        )
        print("="*60)

    def preprocess(self,image):
        if image is None or image.size == 0:
            raise ValueError("YOLO input image is empty")
        source_h,source_w=image.shape[:2]
        size=self.input_size

        if self.preprocess_mode == "letterbox":
            scale=min(float(size)/source_w,float(size)/source_h)
            resized_w=max(1,int(round(source_w*scale)))
            resized_h=max(1,int(round(source_h*scale)))
            resized=cv2.resize(image,(resized_w,resized_h))
            pad_x=(size-resized_w)//2
            pad_y=(size-resized_h)//2
            network_image=np.full(
                (size,size,3),self.letterbox_color,dtype=np.uint8
            )
            network_image[
                pad_y:pad_y+resized_h,
                pad_x:pad_x+resized_w,
            ]=resized
            scale_x=scale
            scale_y=scale
        else:
            network_image=cv2.resize(image,(size,size))
            pad_x=0
            pad_y=0
            scale_x=float(size)/source_w
            scale_y=float(size)/source_h

        network_image=cv2.cvtColor(network_image,cv2.COLOR_BGR2RGB)
        network_image=np.ascontiguousarray(network_image,dtype=np.uint8)
        metadata={
            "source_w":source_w,
            "source_h":source_h,
            "scale_x":scale_x,
            "scale_y":scale_y,
            "pad_x":float(pad_x),
            "pad_y":float(pad_y),
        }
        return network_image,metadata

    @staticmethod
    def _valid_outputs(outputs):
        return (
            outputs is not None and len(outputs) > 0 and
            all(output is not None for output in outputs)
        )

    def _run_rknn(self,network_image):
        # Official Rockchip examples use HWC RGB.  Some converted models keep
        # an explicit batch dimension, so detect the accepted rank once.
        ranks=([self._input_rank] if self._input_rank is not None else [3,4])
        errors=[]
        for rank in ranks:
            model_input=(
                network_image if rank == 3
                else np.expand_dims(network_image,axis=0)
            )
            try:
                outputs=self.rknn.inference(inputs=[model_input])
            except Exception as exc:
                errors.append("rank%d: %s" % (rank,exc))
                continue
            if isinstance(outputs,np.ndarray):
                outputs=[outputs]
            if self._valid_outputs(outputs):
                self._input_rank=rank
                return [np.asarray(output) for output in outputs]
            errors.append("rank%d: runtime returned no outputs" % rank)
        raise RuntimeError(
            "RKNN inference failed for HWC and batched NHWC input: %s"
            % "; ".join(errors)
        )

    def inference(self,image):
        network_image,metadata=self.preprocess(image)
        outputs=self._run_rknn(network_image)
        if not self._printed_output_shapes:
            print(
                "YOLOv8 RKNN input rank=%d output shapes=%s"
                % (self._input_rank,[tuple(item.shape) for item in outputs])
            )
            self._printed_output_shapes=True
        return outputs,metadata

    @staticmethod
    def _sigmoid(values):
        values=np.clip(values,-60.0,60.0)
        return 1.0/(1.0+np.exp(-values))

    @classmethod
    def _as_probabilities(cls,values):
        values=np.asarray(values,dtype=np.float32)
        finite=values[np.isfinite(values)]
        if finite.size and (
            float(finite.min()) < 0.0 or float(finite.max()) > 1.0
        ):
            return cls._sigmoid(values)
        return values

    @staticmethod
    def _softmax(values,axis):
        values=np.asarray(values,dtype=np.float32)
        values=values-np.max(values,axis=axis,keepdims=True)
        exp_values=np.exp(values)
        denominator=np.sum(exp_values,axis=axis,keepdims=True)
        return exp_values/np.maximum(denominator,1e-12)

    @staticmethod
    def _to_four_dimensions(tensor):
        tensor=np.asarray(tensor,dtype=np.float32)
        if tensor.ndim == 3:
            tensor=np.expand_dims(tensor,axis=0)
        if tensor.ndim != 4 or tensor.shape[0] != 1:
            raise ValueError("expected one 4D feature map, got %s" % (
                tensor.shape,
            ))
        return tensor

    @classmethod
    def _box_nchw(cls,tensor):
        tensor=cls._to_four_dimensions(tensor)
        nchw_valid=(tensor.shape[1] >= 8 and tensor.shape[1] % 4 == 0)
        nhwc_valid=(tensor.shape[-1] >= 8 and tensor.shape[-1] % 4 == 0)
        nchw_spatial=(tensor.shape[2] == tensor.shape[3])
        nhwc_spatial=(tensor.shape[1] == tensor.shape[2])
        if nchw_valid and nchw_spatial and not (
            nhwc_valid and nhwc_spatial
        ):
            return tensor
        if nhwc_valid and nhwc_spatial and not (
            nchw_valid and nchw_spatial
        ):
            return tensor.transpose(0,3,1,2)
        if nchw_valid and tensor.shape[1] != tensor.shape[2]:
            return tensor
        if nhwc_valid and tensor.shape[-1] != tensor.shape[1]:
            return tensor.transpose(0,3,1,2)
        if nchw_valid and nhwc_valid:
            # A feature map such as [1,64,64,64] is intrinsically ambiguous;
            # Rockchip's official YOLOv8 outputs are NCHW, so prefer it.
            return tensor
        raise ValueError("cannot identify DFL box channels in %s" % (
            tensor.shape,
        ))

    @classmethod
    def _class_nchw(cls,tensor,class_count):
        tensor=cls._to_four_dimensions(tensor)
        if tensor.shape[1] == class_count:
            return tensor
        if tensor.shape[-1] == class_count:
            return tensor.transpose(0,3,1,2)
        raise ValueError(
            "class tensor %s does not contain %d class channels"
            % (tensor.shape,class_count)
        )

    @classmethod
    def _combined_nchw(cls,tensor,class_count):
        tensor=cls._to_four_dimensions(tensor)

        def valid_channels(channels):
            return (
                channels > class_count and
                (channels-class_count) % 4 == 0 and
                channels-class_count >= 8
            )

        if valid_channels(tensor.shape[1]):
            return tensor
        if valid_channels(tensor.shape[-1]):
            return tensor.transpose(0,3,1,2)
        raise ValueError(
            "cannot split combined YOLOv8 feature map %s for %d classes"
            % (tensor.shape,class_count)
        )

    def _decode_dfl_map(self,position):
        position=self._box_nchw(position)
        batch,channels,grid_h,grid_w=position.shape
        bins=channels//4
        distribution=position.reshape(batch,4,bins,grid_h,grid_w)
        distribution=self._softmax(distribution,axis=2)
        projection=np.arange(bins,dtype=np.float32).reshape(1,1,bins,1,1)
        distance=np.sum(distribution*projection,axis=2)

        grid_x,grid_y=np.meshgrid(
            np.arange(grid_w,dtype=np.float32),
            np.arange(grid_h,dtype=np.float32),
        )
        center_x=grid_x+0.5
        center_y=grid_y+0.5
        stride_x=float(self.input_size)/grid_w
        stride_y=float(self.input_size)/grid_h
        boxes=np.stack((
            (center_x-distance[0,0])*stride_x,
            (center_y-distance[0,1])*stride_y,
            (center_x+distance[0,2])*stride_x,
            (center_y+distance[0,3])*stride_y,
        ),axis=-1)
        return boxes.reshape(-1,4)

    @staticmethod
    def _flatten_classes(class_tensor):
        return class_tensor.transpose(0,2,3,1).reshape(
            -1,class_tensor.shape[1]
        )

    def _filter_class_scores(self,boxes,class_scores):
        class_scores=self._as_probabilities(class_scores)
        class_ids=np.argmax(class_scores,axis=1).astype(np.int32)
        scores=class_scores[
            np.arange(class_scores.shape[0]),class_ids
        ].astype(np.float32)
        mask=np.isfinite(scores) & (scores >= self.conf)
        return boxes[mask],scores[mask],class_ids[mask]

    @staticmethod
    def _concatenate_candidates(boxes,scores,class_ids):
        valid=[index for index,item in enumerate(boxes) if len(item) > 0]
        if not valid:
            return (
                np.empty((0,4),dtype=np.float32),
                np.empty((0,),dtype=np.float32),
                np.empty((0,),dtype=np.int32),
            )
        return (
            np.concatenate([boxes[index] for index in valid],axis=0),
            np.concatenate([scores[index] for index in valid],axis=0),
            np.concatenate([class_ids[index] for index in valid],axis=0),
        )

    def _decode_split_dfl(self,outputs):
        if len(outputs) not in (6,9):
            raise ValueError("split DFL output requires 6 or 9 tensors")
        tensors_per_scale=len(outputs)//3
        all_boxes=[]
        all_scores=[]
        all_classes=[]
        for scale_index in range(3):
            offset=scale_index*tensors_per_scale
            position=self._box_nchw(outputs[offset])
            classes=self._class_nchw(
                outputs[offset+1],len(self.classes)
            )
            if position.shape[2:] != classes.shape[2:]:
                raise ValueError(
                    "DFL box/class spatial shapes do not match: %s vs %s"
                    % (position.shape,classes.shape)
                )
            boxes=self._decode_dfl_map(position)
            class_scores=self._flatten_classes(classes)
            boxes,scores,class_ids=self._filter_class_scores(
                boxes,class_scores
            )
            all_boxes.append(boxes)
            all_scores.append(scores)
            all_classes.append(class_ids)
        return self._concatenate_candidates(
            all_boxes,all_scores,all_classes
        )

    def _decode_combined_dfl(self,outputs):
        if len(outputs) != 3:
            raise ValueError("combined DFL output requires three tensors")
        all_boxes=[]
        all_scores=[]
        all_classes=[]
        class_count=len(self.classes)
        for output in outputs:
            feature=self._combined_nchw(output,class_count)
            box_channels=feature.shape[1]-class_count
            position=feature[:,:box_channels,:,:]
            classes=feature[:,box_channels:,:,:]
            boxes=self._decode_dfl_map(position)
            class_scores=self._flatten_classes(classes)
            boxes,scores,class_ids=self._filter_class_scores(
                boxes,class_scores
            )
            all_boxes.append(boxes)
            all_scores.append(scores)
            all_classes.append(class_ids)
        return self._concatenate_candidates(
            all_boxes,all_scores,all_classes
        )

    def _flat_prediction(self,output):
        prediction=np.asarray(output,dtype=np.float32)
        while prediction.ndim > 2 and prediction.shape[0] == 1:
            prediction=prediction[0]
        if prediction.ndim != 2:
            raise ValueError("flat output must reduce to 2D, got %s" % (
                prediction.shape,
            ))

        expected=(4+len(self.classes),5+len(self.classes))
        if prediction.shape[1] in expected:
            return prediction
        if prediction.shape[0] in expected:
            return prediction.transpose(1,0)

        feature_size=min(prediction.shape)
        if feature_size >= 5 and max(prediction.shape) > feature_size:
            raise ValueError(
                "flat output has %d feature channels, but %d classes require "
                "%d channels; check class_names"
                % (feature_size,len(self.classes),4+len(self.classes))
            )
        raise ValueError("cannot identify flat YOLOv8 output %s" % (
            prediction.shape,
        ))

    def _decode_flat(self,output):
        prediction=self._flat_prediction(output)
        class_count=len(self.classes)
        boxes_xywh=prediction[:,:4]
        if prediction.shape[1] == 5+class_count:
            objectness=self._as_probabilities(prediction[:,4])
            class_scores=self._as_probabilities(prediction[:,5:])
            class_scores=class_scores*objectness.reshape(-1,1)
        else:
            class_scores=self._as_probabilities(prediction[:,4:])

        x=boxes_xywh[:,0]
        y=boxes_xywh[:,1]
        width=boxes_xywh[:,2]
        height=boxes_xywh[:,3]
        boxes=np.stack((
            x-width/2.0,
            y-height/2.0,
            x+width/2.0,
            y+height/2.0,
        ),axis=1)
        return self._filter_class_scores(boxes,class_scores)

    def _decode_outputs(self,outputs):
        errors=[]
        if self.output_format in ("auto","dfl"):
            if len(outputs) in (6,9):
                try:
                    return self._decode_split_dfl(outputs)
                except Exception as exc:
                    errors.append("split DFL: %s" % exc)
            if len(outputs) == 3:
                try:
                    return self._decode_combined_dfl(outputs)
                except Exception as exc:
                    errors.append("combined DFL: %s" % exc)

        if self.output_format in ("auto","flat") and len(outputs) == 1:
            try:
                return self._decode_flat(outputs[0])
            except Exception as exc:
                errors.append("flat: %s" % exc)

        shapes=[tuple(output.shape) for output in outputs]
        raise RuntimeError(
            "Unsupported YOLOv8 RKNN output tensors %s. Decoder attempts: %s"
            % (shapes,"; ".join(errors) if errors else "none")
        )

    @staticmethod
    def _restore_box(box,metadata):
        x1=(float(box[0])-metadata["pad_x"])/metadata["scale_x"]
        y1=(float(box[1])-metadata["pad_y"])/metadata["scale_y"]
        x2=(float(box[2])-metadata["pad_x"])/metadata["scale_x"]
        y2=(float(box[3])-metadata["pad_y"])/metadata["scale_y"]
        source_w=metadata["source_w"]
        source_h=metadata["source_h"]
        x1=max(0,min(int(round(x1)),source_w-1))
        y1=max(0,min(int(round(y1)),source_h-1))
        x2=max(0,min(int(round(x2)),source_w-1))
        y2=max(0,min(int(round(y2)),source_h-1))
        return x1,y1,x2,y2

    def _class_aware_nms(self,boxes,scores,class_ids,metadata):
        restored=[]
        for box,score,class_id in zip(boxes,scores,class_ids):
            x1,y1,x2,y2=self._restore_box(box,metadata)
            if x2 <= x1 or y2 <= y1 or not np.isfinite(score):
                continue
            restored.append((x1,y1,x2,y2,float(score),int(class_id)))
        if not restored:
            return []

        detections=[]
        unique_classes=sorted(set(item[5] for item in restored))
        for class_id in unique_classes:
            class_items=[item for item in restored if item[5] == class_id]
            nms_boxes=[
                [item[0],item[1],item[2]-item[0],item[3]-item[1]]
                for item in class_items
            ]
            nms_scores=[item[4] for item in class_items]
            indices=cv2.dnn.NMSBoxes(
                nms_boxes,nms_scores,self.conf,self.nms
            )
            if indices is None or len(indices) == 0:
                continue
            for index in np.asarray(indices).reshape(-1):
                item=class_items[int(index)]
                label=(
                    self.classes[class_id]
                    if 0 <= class_id < len(self.classes)
                    else str(class_id)
                )
                detections.append({
                    "bbox":(item[0],item[1],item[2],item[3]),
                    "conf":item[4],
                    "class":class_id,
                    "label":label,
                })
        detections.sort(key=lambda item:item["conf"],reverse=True)
        return detections[:self.max_detections]

    def detect(self,image):
        outputs,metadata=self.inference(image)
        boxes,scores,class_ids=self._decode_outputs(outputs)
        if len(boxes) == 0:
            return []
        return self._class_aware_nms(
            boxes,scores,class_ids,metadata
        )

    @staticmethod
    def draw(image,detections):
        if not detections:
            return image
        for detection in detections:
            x1,y1,x2,y2=detection["bbox"]
            confidence=float(detection.get("conf",0.0))
            label=str(detection.get("label",detection.get("class","?")))
            color=(0,255,0)
            cv2.rectangle(image,(x1,y1),(x2,y2),color,2)
            text="%s %.2f" % (label,confidence)
            (text_w,text_h),_=cv2.getTextSize(
                text,cv2.FONT_HERSHEY_SIMPLEX,0.6,2
            )
            label_y=max(text_h+8,y1)
            cv2.rectangle(
                image,
                (x1,label_y-text_h-8),
                (x1+text_w+6,label_y),
                color,
                -1,
            )
            cv2.putText(
                image,
                text,
                (x1+3,label_y-5),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0,0,0),
                2,
            )
        return image

    def release(self):
        if getattr(self,"rknn",None) is not None:
            self.rknn.release()
            self.rknn=None

    def __del__(self):
        try:
            self.release()
        except Exception:
            pass


def main():
    parser=argparse.ArgumentParser(
        description="Run one image through a YOLOv8 RKNN model"
    )
    parser.add_argument("--model",required=True,help="path to .rknn model")
    parser.add_argument("--image",required=True,help="input image path")
    parser.add_argument(
        "--classes",default=",".join(TASK1_CLASS_NAMES),
        help="comma-separated class names in training order",
    )
    parser.add_argument("--conf",type=float,default=0.40)
    parser.add_argument("--nms",type=float,default=0.45)
    parser.add_argument("--imgsz",type=int,default=640)
    parser.add_argument(
        "--preprocess",choices=("letterbox","stretch"),default="letterbox"
    )
    parser.add_argument(
        "--output-format",choices=("auto","flat","dfl"),default="auto"
    )
    parser.add_argument("--output",default="yolov8_rknn_result.jpg")
    args=parser.parse_args()

    image=cv2.imread(args.image)
    if image is None:
        raise RuntimeError("Cannot read image: %s" % args.image)
    detector=YOLODetector(
        weight=args.model,
        conf=args.conf,
        nms=args.nms,
        input_size=args.imgsz,
        preprocess_mode=args.preprocess,
        class_names=args.classes,
        output_format=args.output_format,
    )
    try:
        detections=detector.detect(image)
        for detection in detections:
            print(detection)
        result=detector.draw(image.copy(),detections)
        if not cv2.imwrite(args.output,result):
            raise RuntimeError("Cannot write result image: %s" % args.output)
        print("detections=%d result=%s" % (len(detections),args.output))
    finally:
        detector.release()


if __name__ == "__main__":
    main()
